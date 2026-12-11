//! Virtual CAN bus: arbitration, frame timing, load and fault injection.
//!
//! Frames are scheduled in `(arrival, identifier)` order, which is what
//! arbitration does on a real bus: when several nodes start transmitting in the
//! same bit time, the lowest identifier wins and the others retry after the
//! current frame. That ordering matters for the DM motor bus, where feedback
//! frames from all 23 motors share one 1 Mbps channel.

use std::collections::VecDeque;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use crate::protocol::CanChannel;
use crate::{Error, Result};

use super::frame::CanFrame;

/// Counters for one channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CanStats {
    /// Frames accepted onto the bus.
    pub frames: u64,
    /// Frames dropped by fault injection or while bus-off.
    pub dropped: u64,
    /// Bus errors (a rejected send while bus-off counts as one).
    pub errors: u64,
    /// Total time the bus was busy, microseconds.
    pub busy_us: u64,
    /// Number of times the bus entered bus-off.
    pub bus_off_events: u32,
}

#[derive(Debug)]
struct Scheduled {
    arrival_us: u64,
    end_us: u64,
    frame: CanFrame,
}

/// One virtual CAN channel.
#[derive(Debug)]
pub struct VirtualCan {
    name: String,
    bitrate: u32,
    now_us: u64,
    busy_until_us: u64,
    queue: VecDeque<Scheduled>,
    completed: VecDeque<Scheduled>,
    stats: CanStats,
    drop_rate: f32,
    bus_off: bool,
    rng: StdRng,
}

impl VirtualCan {
    /// Create a channel at `bitrate` bits per second.
    pub fn new(name: impl Into<String>, bitrate: u32, seed: u64) -> Result<Self> {
        if bitrate == 0 {
            return Err(Error::Bus("CAN bitrate must be positive".into()));
        }
        Ok(Self {
            name: name.into(),
            bitrate,
            now_us: 0,
            busy_until_us: 0,
            queue: VecDeque::new(),
            completed: VecDeque::new(),
            stats: CanStats::default(),
            drop_rate: 0.0,
            bus_off: false,
            rng: StdRng::seed_from_u64(seed),
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn bitrate(&self) -> u32 {
        self.bitrate
    }

    pub fn now_us(&self) -> u64 {
        self.now_us
    }

    pub fn stats(&self) -> CanStats {
        self.stats
    }

    pub fn is_bus_off(&self) -> bool {
        self.bus_off
    }

    /// Drop a fraction of transmitted frames (`0..=1`).
    pub fn set_drop_rate(&mut self, rate: f32) {
        self.drop_rate = rate.clamp(0.0, 1.0);
    }

    pub fn drop_rate(&self) -> f32 {
        self.drop_rate
    }

    /// Force the channel into (or out of) bus-off.
    pub fn set_bus_off(&mut self, bus_off: bool) {
        if bus_off && !self.bus_off {
            self.stats.bus_off_events += 1;
            self.stats.errors += 1;
        }
        self.bus_off = bus_off;
    }

    /// Queue a frame. Returns `false` when fault injection discarded it.
    pub fn send(&mut self, mut frame: CanFrame) -> bool {
        if self.bus_off {
            self.stats.dropped += 1;
            self.stats.errors += 1;
            return false;
        }
        if self.drop_rate > 0.0 && self.rng.random::<f32>() < self.drop_rate {
            self.stats.dropped += 1;
            return false;
        }

        frame.timestamp_us = self.now_us;
        let position = self
            .queue
            .iter()
            .position(|queued| (queued.arrival_us, queued.frame.id) > (self.now_us, frame.id))
            .unwrap_or(self.queue.len());
        self.queue.insert(
            position,
            Scheduled {
                arrival_us: self.now_us,
                end_us: 0,
                frame,
            },
        );
        self.stats.frames += 1;
        true
    }

    /// Advance the bus clock by `dt_us` and schedule everything that is due.
    pub fn advance(&mut self, dt_us: u64) {
        self.now_us = self.now_us.saturating_add(dt_us);
        self.flush();
    }

    /// Frames that finished transmitting, in completion order.
    pub fn receive(&mut self) -> Vec<CanFrame> {
        self.flush();
        let mut out = Vec::new();
        while let Some(front) = self.completed.front() {
            if front.end_us > self.now_us {
                break;
            }
            let scheduled = self.completed.pop_front().expect("front checked");
            out.push(scheduled.frame);
        }
        out
    }

    /// Bus utilisation in `0..=1` since the channel was created.
    pub fn load(&self) -> f32 {
        if self.now_us == 0 {
            return 0.0;
        }
        (self.stats.busy_us as f64 / self.now_us as f64).min(1.0) as f32
    }

    /// Snapshot for the telemetry stream.
    pub fn snapshot(&self) -> CanChannel {
        let seconds = self.now_us as f64 / 1_000_000.0;
        let frames_per_s = if seconds > 0.0 {
            (self.stats.frames as f64 / seconds) as u32
        } else {
            0
        };
        CanChannel {
            load: self.load(),
            frames_per_s,
            errors: self.stats.errors.min(u64::from(u32::MAX)) as u32,
            bus_off: self.bus_off,
        }
    }

    /// Transmission time of one frame, rounded up to whole microseconds.
    fn duration_us(&self, frame: &CanFrame) -> u64 {
        let bits = u64::from(frame.wire_bits());
        let bitrate = u64::from(self.bitrate);
        (bits * 1_000_000).div_ceil(bitrate)
    }

    fn flush(&mut self) {
        while let Some(front) = self.queue.front() {
            if front.arrival_us > self.now_us {
                break;
            }
            let mut scheduled = self.queue.pop_front().expect("front checked");
            let duration = self.duration_us(&scheduled.frame);
            let start = self.busy_until_us.max(scheduled.arrival_us);
            scheduled.end_us = start + duration;
            self.busy_until_us = scheduled.end_us;
            self.stats.busy_us += duration;
            scheduled.frame.timestamp_us = scheduled.end_us;
            self.completed.push_back(scheduled);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bus() -> VirtualCan {
        VirtualCan::new("can0", 1_000_000, 42).unwrap()
    }

    fn frame(id: u32) -> CanFrame {
        CanFrame::from_payload(id, &[0u8; 8])
    }

    #[test]
    fn rejects_a_zero_bitrate() {
        assert!(VirtualCan::new("can0", 0, 1).is_err());
    }

    #[test]
    fn one_frame_takes_111_microseconds_at_one_megabit() {
        let mut bus = bus();
        assert!(bus.send(frame(1)));
        bus.advance(200);
        let frames = bus.receive();
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].timestamp_us, 111);
        assert_eq!(bus.stats().busy_us, 111);
    }

    #[test]
    fn arbitration_orders_simultaneous_frames_by_identifier() {
        let mut bus = bus();
        for id in [7, 3, 9, 1] {
            assert!(bus.send(frame(id)));
        }
        bus.advance(1_000);
        let ids: Vec<u32> = bus.receive().iter().map(|frame| frame.id).collect();
        assert_eq!(ids, vec![1, 3, 7, 9]);
    }

    #[test]
    fn frames_are_serialised_on_the_bus() {
        let mut bus = bus();
        bus.send(frame(1));
        bus.send(frame(2));
        bus.advance(300);
        let frames = bus.receive();
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].timestamp_us, 111);
        assert_eq!(frames[1].timestamp_us, 222);
    }

    #[test]
    fn receive_only_returns_completed_frames() {
        let mut bus = bus();
        bus.send(frame(1));
        bus.advance(50);
        assert!(bus.receive().is_empty());
        bus.advance(100);
        assert_eq!(bus.receive().len(), 1);
    }

    #[test]
    fn drop_injection_discards_frames() {
        let mut bus = bus();
        bus.set_drop_rate(1.0);
        assert!(!bus.send(frame(1)));
        bus.advance(1_000);
        assert!(bus.receive().is_empty());
        assert_eq!(bus.stats().dropped, 1);
        assert_eq!(bus.stats().frames, 0);
    }

    #[test]
    fn bus_off_rejects_and_counts_errors() {
        let mut bus = bus();
        bus.set_bus_off(true);
        assert!(bus.is_bus_off());
        assert!(!bus.send(frame(1)));
        assert_eq!(bus.stats().errors, 2); // one for entering, one for the send
        assert_eq!(bus.stats().bus_off_events, 1);

        bus.set_bus_off(false);
        assert!(bus.send(frame(1)));
        bus.advance(200);
        assert_eq!(bus.receive().len(), 1);
    }

    #[test]
    fn load_saturates_on_a_busy_channel() {
        let mut bus = bus();
        // 111 µs per frame, one frame every 111 µs => full utilisation.
        for _ in 0..10 {
            bus.send(frame(1));
        }
        bus.advance(1_110);
        assert!((bus.load() - 1.0).abs() < 1e-3, "load = {}", bus.load());

        let snapshot = bus.snapshot();
        assert!((snapshot.load - 1.0).abs() < 1e-3);
        assert!(!snapshot.bus_off);
        assert_eq!(snapshot.frames_per_s, 9009);
    }

    #[test]
    fn idle_bus_reports_zero_load() {
        let bus = bus();
        assert_eq!(bus.load(), 0.0);
        assert_eq!(bus.snapshot().frames_per_s, 0);
    }

    #[test]
    fn a_channel_reports_its_configuration() {
        let channel = bus();
        assert_eq!(channel.name(), "can0");
        assert_eq!(channel.bitrate(), 1_000_000);
        assert_eq!(channel.now_us(), 0);
        assert!(!channel.is_bus_off());
        assert_eq!(channel.stats(), CanStats::default());
        assert_eq!(channel.drop_rate(), 0.0);

        let mut channel = bus();
        channel.set_drop_rate(2.0);
        assert_eq!(channel.drop_rate(), 1.0, "the rate is clamped");
        channel.set_drop_rate(-1.0);
        assert_eq!(channel.drop_rate(), 0.0);
    }
}
