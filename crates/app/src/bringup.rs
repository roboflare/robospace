//! `sim up`: expose the engine as hardware for the unmodified deploy stack.
//!
//! In this mode the engine runs without a policy of its own. The deploy
//! stack's inference node sends DM MIT commands on `can0..3` and reads HIPNUC
//! frames from a serial port; [`HardwareBridge`] turns those frames into joint
//! targets and turns the measured state back into feedback frames, so the
//! stack's own `/init_motors`, `/set_zeros` and 100 ms watchdog see exactly
//! what they see on the robot.
//!
//! Four links exist: `topic` (nothing is exported), `vcan` (SocketCAN plus a
//! PTY for the IMU), `pty` (the IMU only) and `tcp` (a relay to
//! `robospace-agent`, which owns the interfaces on the robot).

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, anyhow, bail};
use robospace_core::JOINT_COUNT;
use robospace_core::bus::{
    HardwareBridge, MotorSlotSpec, OutboundFrame, RelayConnection, RelayMessage, RelayServer,
};
use robospace_core::config::{InterfaceOverride, SimMode};
use robospace_core::devices::hipnuc_imu::Hi81;
use robospace_core::protocol::{CmdVel, JointState};
use robospace_core::sim::Engine;
use serde::Serialize;

#[cfg(unix)]
use robospace_core::bus::pty::PtySerial;
#[cfg(target_os = "linux")]
use robospace_core::bus::vcan::VcanBus;

/// How often the IMU frame is produced; a HIPNUC HI81 outputs at up to 400 Hz
/// and the deploy stack's IMU node is happy with anything in that range.
const IMU_PERIOD_S: f32 = 0.005;
/// How often the bring-up status line is printed.
const STATUS_PERIOD: Duration = Duration::from_secs(1);
/// SocketCAN bitrate named by the setup hint; `vcan` ignores it, a real
/// interface must have been brought up with the same value.
pub const DEFAULT_BITRATE: u32 = 1_000_000;

/// Everything `sim up` needs that is not the engine.
pub struct Options {
    pub mode: SimMode,
    pub config_out: Option<PathBuf>,
    /// Relay listen address, `tcp` only.
    pub bind: String,
    /// CAN interface names, in channel order.
    pub can: Vec<String>,
    /// Bitrate the setup hint names for the CAN interfaces; only `vcan` reads
    /// it.
    #[cfg_attr(not(target_os = "linux"), allow(dead_code))]
    pub bitrate: u32,
    /// Stop after this many simulated seconds; `0` runs until interrupted.
    pub duration: f32,
    /// `robot.yaml: motors.motor_interface`, kept when a mode only changes the
    /// IMU so the written override stays complete.
    #[cfg_attr(not(unix), allow(dead_code))]
    pub motor_interface: Vec<String>,
    /// `robot.yaml: motors.master_id_offset`.
    pub master_offset: u16,
}

/// What one bring-up run did, for `--json`.
#[derive(Debug, Clone, Serialize)]
pub struct Summary {
    pub mode: SimMode,
    pub sim_time: f64,
    pub ticks: u64,
    pub motors: usize,
    pub motors_online: usize,
    pub enabled: bool,
    pub can_rx: u64,
    pub can_tx: u64,
    pub can_dropped: u64,
    pub imu_tx: u64,
    pub imu_dropped: u64,
    pub imu_interface: Option<String>,
    pub motor_interface: Vec<String>,
}

/// Frame counters for the status line and the summary.
#[derive(Debug, Clone, Copy, Default)]
struct Counters {
    can_rx: u64,
    can_tx: u64,
    can_dropped: u64,
    imu_tx: u64,
    imu_dropped: u64,
}

/// The hardware side of a bring-up run.
enum Link {
    /// Nothing is exported; the engine simply holds its pose.
    None,
    /// `can0..3` over SocketCAN, IMU over a PTY.
    #[cfg(target_os = "linux")]
    Vcan { buses: Vec<VcanBus>, imu: PtySerial },
    /// IMU over a PTY; the motors are real hardware.
    #[cfg(unix)]
    Pty(PtySerial),
    /// Relay to `robospace-agent`; a reader thread owns the read half.
    Tcp {
        writer: robospace_core::bus::RelayConnection,
        inbox: Receiver<RelayMessage>,
        announced: bool,
    },
}

/// A link plus the override config it implies.
struct Opened {
    link: Link,
    interface_override: Option<InterfaceOverride>,
}

/// Run the bring-up loop until `options.duration` expires or the link dies.
pub fn run(mut engine: Engine, options: Options) -> Result<Summary> {
    let Opened {
        mut link,
        interface_override,
    } = open(&options)?;

    let specs: Vec<MotorSlotSpec> = (0..JOINT_COUNT)
        .filter_map(|joint| {
            engine
                .robot()
                .binding(joint)
                .map(|binding| MotorSlotSpec::from_binding(joint, binding))
        })
        .collect();
    if specs.is_empty() {
        bail!("the robot description declares no motor bindings");
    }
    let mut bridge = HardwareBridge::new(specs, options.master_offset);

    // The deploy stack powers the robot up at zero and then ramps to its
    // default pose, exactly like the `stand` scenario.
    engine.set_scenario("sim-up");
    engine.reset_pose([0.0; JOINT_COUNT]);
    engine.set_targets(engine.default_targets());
    engine.set_cmd(CmdVel::zero());

    let dt = 1.0 / engine.config().rate_hz.max(1) as f32;
    let rtf = engine.config().realtime_factor;
    let start = Instant::now();
    let mut next_tick = start;
    let mut next_status = start + STATUS_PERIOD;
    let mut imu_acc = 0.0f32;
    let mut counters = Counters::default();
    let mut ticks = 0u64;

    loop {
        let now_us = u64::try_from(start.elapsed().as_micros()).unwrap_or(u64::MAX);
        let joints = engine.snapshot().joints;
        poll(&mut link, &mut bridge, &joints, now_us, &mut counters)?;

        // A disabled motor ignores position commands on the real robot, so the
        // simulated one does too until `/init_motors` has run.
        if bridge.enabled() {
            engine.set_targets(bridge.targets());
        }
        engine.step(dt)?;
        ticks += 1;

        let snapshot = engine.snapshot();
        let feedback = bridge.feedback(&snapshot.joints);
        imu_acc += dt;
        let imu = if imu_acc >= IMU_PERIOD_S {
            imu_acc = 0.0;
            Some(Hi81::from_sample(&snapshot.imu).encode())
        } else {
            None
        };
        publish(
            &mut link,
            &feedback,
            imu.as_ref().map(|frame| frame.as_slice()),
            &mut counters,
        )?;

        if Instant::now() >= next_status {
            next_status += STATUS_PERIOD;
            println!(
                "  t {:5.1} s  motors {}/{} online  enabled {}  can {} rx / {} tx  imu {}  rtf {:.2}",
                snapshot.sim_time,
                bridge.online(now_us),
                bridge.motors(),
                if bridge.enabled() { "yes" } else { "no " },
                counters.can_rx,
                counters.can_tx,
                counters.imu_tx,
                snapshot.realtime_factor,
            );
        }

        if options.duration > 0.0 && snapshot.sim_time >= f64::from(options.duration) {
            break;
        }

        if rtf > 0.0 {
            next_tick += Duration::from_secs_f32(dt / rtf);
            let now = Instant::now();
            if next_tick > now {
                thread::sleep(next_tick - now);
            } else if now.duration_since(next_tick) > Duration::from_millis(200) {
                // Far behind (a rebuild, a scheduler hiccup): do not catch up
                // by running a burst of ticks.
                next_tick = now;
            }
        }
    }

    let snapshot = engine.snapshot();
    let interface_override = interface_override.as_ref();
    Ok(Summary {
        mode: options.mode,
        sim_time: snapshot.sim_time,
        ticks,
        motors: bridge.motors(),
        motors_online: bridge
            .online(u64::try_from(start.elapsed().as_micros()).unwrap_or(u64::MAX)),
        enabled: bridge.enabled(),
        can_rx: counters.can_rx,
        can_tx: counters.can_tx,
        can_dropped: counters.can_dropped,
        imu_tx: counters.imu_tx,
        imu_dropped: counters.imu_dropped,
        imu_interface: interface_override.map(|over| over.imu.imu_interface.clone()),
        motor_interface: interface_override
            .map(|over| over.motors.motor_interface.clone())
            .unwrap_or_else(|| options.can.clone()),
    })
}

/// Open the link for `options.mode`, writing the override config when asked.
fn open(options: &Options) -> Result<Opened> {
    match options.mode {
        SimMode::Topic => {
            if options.config_out.is_some() {
                bail!(
                    "`--config-out` needs an interface mode (`--mode vcan` or `--mode pty`); \
                     topic mode exports no device for the deploy stack to open"
                );
            }
            println!("bring-up: no hardware interface; the engine holds its pose");
            Ok(Opened {
                link: Link::None,
                interface_override: None,
            })
        }
        SimMode::Vcan => {
            #[cfg(target_os = "linux")]
            {
                let buses = options
                    .can
                    .iter()
                    .map(|name| VcanBus::open(name, options.bitrate))
                    .collect::<robospace_core::Result<Vec<_>>>()
                    .context("opening the SocketCAN interfaces")?;
                let imu = PtySerial::open().context("allocating the IMU PTY")?;
                let interface_override = InterfaceOverride::new(
                    options.can.clone(),
                    imu.slave_path().display().to_string(),
                )?;
                write_override(options, &interface_override)?;
                println!(
                    "bring-up: motors {} (SocketCAN)  imu {} (HIPNUC @{} baud)",
                    options.can.join(", "),
                    imu.slave_path().display(),
                    interface_override.imu.baudrate
                );
                Ok(Opened {
                    link: Link::Vcan { buses, imu },
                    interface_override: Some(interface_override),
                })
            }
            #[cfg(not(target_os = "linux"))]
            {
                bail!(
                    "`--mode vcan` needs Linux (SocketCAN); use `--mode tcp` with \
                     robospace-agent on the robot"
                )
            }
        }
        SimMode::Pty => {
            #[cfg(unix)]
            {
                let imu = PtySerial::open().context("allocating the IMU PTY")?;
                let interface_override = InterfaceOverride::new(
                    options.motor_interface.clone(),
                    imu.slave_path().display().to_string(),
                )?;
                write_override(options, &interface_override)?;
                println!(
                    "bring-up: imu {} (HIPNUC @{} baud)  motors unchanged ({})",
                    imu.slave_path().display(),
                    interface_override.imu.baudrate,
                    options.motor_interface.join(", ")
                );
                Ok(Opened {
                    link: Link::Pty(imu),
                    interface_override: Some(interface_override),
                })
            }
            #[cfg(not(unix))]
            {
                bail!("`--mode pty` needs a unix host; use `--mode tcp` instead")
            }
        }
        SimMode::Tcp => {
            if options.config_out.is_some() {
                bail!(
                    "`--config-out` is for `vcan`/`pty`; in tcp mode the interfaces belong to the \
                     agent on the robot"
                );
            }
            let server =
                RelayServer::bind(options.bind.as_str()).context("binding the relay listener")?;
            println!(
                "bring-up: waiting for `robospace-agent --host {}`",
                server.local_addr()?
            );
            let mut reader = server.accept().context("accepting the agent")?;
            println!("bring-up: agent {} connected", reader.peer());
            let writer = reader.try_clone().context("cloning the relay socket")?;
            let (sender, inbox) = mpsc::channel();
            thread::spawn(move || {
                // `Err` and a clean end of stream both end the session.
                while let Ok(Some(message)) = reader.recv() {
                    if sender.send(message).is_err() {
                        break;
                    }
                }
            });
            Ok(Opened {
                link: Link::Tcp {
                    writer,
                    inbox,
                    announced: false,
                },
                interface_override: None,
            })
        }
    }
}

/// Write the override config; only the `vcan` and `pty` links have one.
#[cfg(unix)]
fn write_override(options: &Options, interface_override: &InterfaceOverride) -> Result<()> {
    let Some(path) = &options.config_out else {
        return Ok(());
    };
    interface_override
        .write(path)
        .with_context(|| format!("writing the override config to {}", path.display()))?;
    println!("bring-up: override config {}", path.display());
    Ok(())
}

/// Consume everything the deploy stack sent since the last tick.
fn poll(
    link: &mut Link,
    bridge: &mut HardwareBridge,
    joints: &JointState,
    now_us: u64,
    counters: &mut Counters,
) -> Result<()> {
    match link {
        Link::None => {}
        #[cfg(target_os = "linux")]
        Link::Vcan { buses, .. } => {
            for bus in buses.iter() {
                for frame in bus.receive()? {
                    bridge.ingest(&frame, joints, now_us);
                    counters.can_rx += 1;
                }
            }
        }
        #[cfg(unix)]
        Link::Pty(_) => {}
        Link::Tcp {
            writer,
            inbox,
            announced,
        } => loop {
            match inbox.try_recv() {
                Ok(RelayMessage::Can { frame, .. }) => {
                    bridge.ingest(&frame, joints, now_us);
                    counters.can_rx += 1;
                }
                Ok(RelayMessage::Ping { seq }) => {
                    send_to_agent(writer, &RelayMessage::Pong { seq })?
                }
                Ok(RelayMessage::Hello { can, imu, version }) => {
                    if !*announced {
                        *announced = true;
                        println!(
                            "bring-up: agent speaks relay v{version}, can [{}], imu {}",
                            can.join(", "),
                            imu.as_deref().unwrap_or("off")
                        );
                    }
                }
                Ok(RelayMessage::Imu { .. }) | Ok(RelayMessage::Pong { .. }) => {}
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    bail!("the agent disconnected; restart it to continue")
                }
            }
        },
    }
    Ok(())
}

/// Send feedback frames and one IMU frame.
fn publish(
    link: &mut Link,
    feedback: &[OutboundFrame],
    imu: Option<&[u8]>,
    counters: &mut Counters,
) -> Result<()> {
    match link {
        Link::None => {}
        #[cfg(target_os = "linux")]
        Link::Vcan { buses, imu: pty } => {
            for outbound in feedback {
                let Some(bus) = buses.get(usize::from(outbound.channel)) else {
                    counters.can_dropped += 1;
                    continue;
                };
                if bus.send(&outbound.frame)? {
                    counters.can_tx += 1;
                } else {
                    counters.can_dropped += 1;
                }
            }
            write_imu(pty, imu, counters)?;
        }
        #[cfg(unix)]
        Link::Pty(pty) => write_imu(pty, imu, counters)?,
        Link::Tcp { writer, .. } => {
            for outbound in feedback {
                send_to_agent(
                    writer,
                    &RelayMessage::Can {
                        channel: outbound.channel,
                        frame: outbound.frame,
                    },
                )?;
                counters.can_tx += 1;
            }
            if let Some(bytes) = imu {
                send_to_agent(
                    writer,
                    &RelayMessage::Imu {
                        bytes: bytes.to_vec(),
                    },
                )?;
                counters.imu_tx += 1;
            }
        }
    }
    Ok(())
}

/// Send one message to the agent.
///
/// The reader thread usually notices a closed relay first, but a write can reach
/// a dead peer before that thread is scheduled. Both mean the same thing, so
/// both report a disconnect instead of a raw transport error.
fn send_to_agent(writer: &mut RelayConnection, message: &RelayMessage) -> Result<()> {
    writer
        .send(message)
        .map_err(|error| anyhow!("the agent disconnected; restart it to continue ({error})"))
}

/// Write one IMU frame, counting a full PTY buffer as a dropped frame.
#[cfg(unix)]
fn write_imu(pty: &mut PtySerial, imu: Option<&[u8]>, counters: &mut Counters) -> Result<()> {
    let Some(bytes) = imu else {
        return Ok(());
    };
    if pty.write_frame(bytes)? {
        counters.imu_tx += 1;
    } else {
        counters.imu_dropped += 1;
    }
    Ok(())
}

/// Print the closing line of a bring-up run.
pub fn print_summary(summary: &Summary) {
    println!(
        "sim up {}: {:.1} s sim  {} ticks  motors {}/{} online  enabled {}",
        summary.mode,
        summary.sim_time,
        summary.ticks,
        summary.motors_online,
        summary.motors,
        if summary.enabled { "yes" } else { "no" }
    );
    println!(
        "  can {} rx / {} tx ({} dropped)  imu {} tx ({} dropped)",
        summary.can_rx, summary.can_tx, summary.can_dropped, summary.imu_tx, summary.imu_dropped
    );
    if let Some(imu) = &summary.imu_interface {
        println!("  imu_interface   {imu}");
    }
    // `topic` exports no device, so the interface list and the enable note
    // would describe something that was never offered.
    if summary.mode == SimMode::Topic {
        return;
    }
    println!("  motor_interface {}", summary.motor_interface.join(", "));
    if !summary.enabled {
        println!(
            "  note: no `/init_motors` arrived, so no command was applied; start the deploy \
             stack against this interface"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The engine the CLI would build, or `None` when the pinned bundle is not
    /// installed (the core fixtures skip the same way).
    fn prepared() -> Option<crate::Prepared> {
        let layout = robospace_core::AssetLayout::discover();
        if !layout.bundle_dir().join("robot.yaml").is_file() {
            eprintln!("skipping a bring-up test: no asset bundle installed");
            return None;
        }
        let args = crate::tests::run_args();
        Some(
            crate::prepare_run(&args, &robospace_core::AppConfig::default(), "stand")
                .expect("the engine the CLI builds"),
        )
    }

    fn options(mode: SimMode) -> Options {
        Options {
            mode,
            config_out: None,
            bind: "127.0.0.1:0".to_string(),
            can: vec!["can0".to_string(), "can1".to_string()],
            bitrate: DEFAULT_BITRATE,
            duration: 0.02,
            // The override config the deploy stack reads always names all four
            // channels, so the PTY mode keeps the robot's own list.
            motor_interface: vec![
                "can0".to_string(),
                "can1".to_string(),
                "can2".to_string(),
                "can3".to_string(),
            ],
            master_offset: 16,
        }
    }

    #[test]
    fn topic_mode_runs_the_engine_without_exporting_hardware() {
        let Some(prepared) = prepared() else {
            return;
        };
        let summary = run(prepared.engine, options(SimMode::Topic)).expect("bring-up");
        assert_eq!(summary.mode, SimMode::Topic);
        assert_eq!(summary.motors, JOINT_COUNT);
        assert!(summary.ticks > 0, "the loop stepped");
        assert!(summary.sim_time > 0.0, "the clock advanced");
        assert_eq!(summary.imu_tx, 0, "topic mode exports no IMU");
        assert_eq!(summary.imu_interface, None);
        assert_eq!(summary.motor_interface, vec!["can0", "can1"]);
        print_summary(&summary);
    }

    #[test]
    fn topic_mode_refuses_an_override_config() {
        let mut options = options(SimMode::Topic);
        options.config_out = Some(PathBuf::from("override.yaml"));
        let error = match open(&options) {
            Ok(_) => panic!("topic mode has no interface to override"),
            Err(error) => error.to_string(),
        };
        assert!(error.contains("config-out"), "{error}");
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn vcan_mode_reports_a_missing_interface_without_creating_it() {
        let mut options = options(SimMode::Vcan);
        // Matching the core fixture's deliberately absent interface; this
        // cannot become a real vcan link by accident.
        options.can = vec!["robospace-missing0".to_string()];
        let error = match open(&options) {
            Ok(_) => panic!("an absent SocketCAN interface must not open"),
            Err(error) => format!("{error:#}"),
        };
        assert!(error.contains("robospace-missing0"), "{error}");
        assert!(error.contains("modprobe vcan"), "{error}");
    }

    #[test]
    #[cfg(unix)]
    fn writing_an_override_into_a_missing_directory_is_reported() {
        let dir = tempfile::tempdir().unwrap();
        let interface = InterfaceOverride::new(
            (0..4).map(|index| format!("can{index}")).collect(),
            "/dev/pts/0".to_string(),
        )
        .unwrap();
        let mut options = options(SimMode::Pty);
        options.config_out = Some(dir.path().join("missing/override.yaml"));
        let error = write_override(&options, &interface)
            .unwrap_err()
            .to_string();
        assert!(error.contains("writing the override config"), "{error}");
    }

    #[test]
    #[cfg(unix)]
    fn pty_mode_exports_the_imu_and_writes_the_override() {
        let Some(prepared) = prepared() else {
            return;
        };
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("override.yaml");
        let mut options = options(SimMode::Pty);
        options.config_out = Some(path.clone());

        let summary = run(prepared.engine, options).expect("bring-up");
        assert_eq!(summary.mode, SimMode::Pty);
        assert!(summary.imu_tx > 0, "the IMU frame was written");
        let interface = summary.imu_interface.expect("the PTY path is reported");
        assert!(interface.starts_with("/dev/pts/"), "{interface}");
        assert!(path.is_file(), "the override config was written");
        let written = std::fs::read_to_string(&path).unwrap();
        assert!(written.contains(&interface), "{written}");
    }
}
