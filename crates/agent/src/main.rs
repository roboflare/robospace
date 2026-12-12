//! `robospace-agent`: bridge a real RDK X5 CAN/IMU stack to the simulator.

use std::process::ExitCode;

use clap::Parser;
use robospace_agent::loopback;

#[cfg(target_os = "linux")]
use robospace_agent::{RELAY_VERSION, RelayMessage, relay};
#[cfg(target_os = "linux")]
use robospace_core::bus::tcp;
#[cfg(target_os = "linux")]
use std::net::TcpStream;
#[cfg(target_os = "linux")]
use std::path::PathBuf;
#[cfg(target_os = "linux")]
use std::time::Duration;

#[derive(Parser, Debug)]
#[command(name = "robospace-agent", version, about = None, long_about = None)]
struct Cli {
    /// Simulator relay address.
    #[arg(long, default_value = "127.0.0.1:8771")]
    host: String,

    /// CAN interfaces, in channel order.
    #[arg(long, value_delimiter = ',', default_value = "can0,can1,can2,can3")]
    can: Vec<String>,

    /// IMU serial port; pass `none` to run without one.
    #[arg(long, default_value = "/dev/ttyUSB0")]
    imu: String,

    /// IMU baud rate.
    #[arg(long, default_value_t = 921_600)]
    baud: u32,

    /// Run the in-process round trip and exit; needs no hardware.
    #[arg(long)]
    loopback: bool,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::from(2)
        }
    }
}

fn run(cli: Cli) -> Result<(), String> {
    if cli.loopback {
        loopback().map_err(|error| format!("loopback failed: {error}"))?;
        println!("loopback ok: a CAN frame crossed the relay both ways");
        return Ok(());
    }

    #[cfg(target_os = "linux")]
    {
        let imu = if cli.imu.eq_ignore_ascii_case("none") {
            None
        } else {
            Some(PathBuf::from(&cli.imu))
        };
        let imu_label = imu
            .as_ref()
            .map(|path| path.display().to_string())
            .unwrap_or_else(|| "off".to_string());
        let mut transport =
            robospace_agent::linux::HardwareTransport::open(&cli.can, imu.as_deref(), cli.baud)?;
        let mut stream = connect(&cli.host)?;
        tcp::write_message(
            &mut stream,
            &RelayMessage::Hello {
                version: RELAY_VERSION,
                can: cli.can.clone(),
                imu: imu.map(|path| path.display().to_string()),
            },
        )
        .map_err(|error| format!("sending the hello: {error}"))?;
        println!(
            "relay connected to {} ({} CAN interfaces, imu {imu_label})",
            cli.host,
            cli.can.len(),
        );
        relay(stream, &mut transport).map_err(|error| format!("relay stopped: {error}"))
    }

    #[cfg(not(target_os = "linux"))]
    {
        // Naming the requested setup keeps the CLI identical on every host and
        // says what the Linux build would have done with it.
        Err(format!(
            "the hardware transport needs Linux (the RDK X5): --host {} --can {} --imu {} --baud \
             {}; use --loopback here",
            cli.host,
            cli.can.join(","),
            cli.imu,
            cli.baud
        ))
    }
}

/// Connect with a short retry, because `sim up` may not be listening yet.
#[cfg(target_os = "linux")]
fn connect(host: &str) -> Result<TcpStream, String> {
    let mut last = String::new();
    for _ in 0..30 {
        match TcpStream::connect(host) {
            Ok(stream) => return Ok(stream),
            Err(error) => {
                last = error.to_string();
                std::thread::sleep(Duration::from_millis(200));
            }
        }
    }
    Err(format!("connecting to {host}: {last}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_defaults_match_the_documented_setup() {
        let cli = Cli::try_parse_from(["robospace-agent"]).unwrap();
        assert_eq!(cli.host, "127.0.0.1:8771");
        assert_eq!(cli.can, ["can0", "can1", "can2", "can3"]);
        assert_eq!(cli.imu, "/dev/ttyUSB0");
        assert_eq!(cli.baud, 921_600);
        assert!(!cli.loopback);
    }

    #[test]
    fn the_loopback_flag_runs_the_round_trip() {
        let cli = Cli::try_parse_from(["robospace-agent", "--loopback"]).unwrap();
        run(cli).expect("the in-process round trip must succeed");
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn a_missing_can_interface_names_itself_and_the_setup_script() {
        let cli = Cli::try_parse_from([
            "robospace-agent",
            "--can",
            "robospace-test-missing-can",
            "--imu",
            "none",
        ])
        .unwrap();
        let error = run(cli).expect_err("a missing interface must fail");
        assert!(error.contains("robospace-test-missing-can"), "{error}");
    }

    #[test]
    fn explicit_cli_options_are_parsed() {
        let cli = Cli::try_parse_from([
            "robospace-agent",
            "--host",
            "127.0.0.1:9000",
            "--can",
            "canA,canB",
            "--imu",
            "/dev/ttyS9",
            "--baud",
            "460800",
        ])
        .unwrap();
        assert_eq!(cli.host, "127.0.0.1:9000");
        assert_eq!(cli.can, ["canA", "canB"]);
        assert_eq!(cli.imu, "/dev/ttyS9");
        assert_eq!(cli.baud, 460_800);
        assert!(!cli.loopback);
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn a_custom_imu_path_is_used_before_the_hardware_open_fails() {
        let cli = Cli::try_parse_from([
            "robospace-agent",
            "--can",
            "robospace-test-missing-can",
            "--imu",
            "/dev/robospace-test-imu",
        ])
        .unwrap();
        let error = run(cli).expect_err("a missing interface must fail");
        assert!(error.contains("robospace-test-missing-can"), "{error}");
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn connect_reaches_a_listening_socket() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let stream = connect(&address.to_string()).expect("connect to the listener");
        assert_eq!(stream.peer_addr().unwrap(), address);
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn connect_reports_a_refused_address() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        drop(listener);
        let host = address.to_string();
        let error = connect(&host).expect_err("nothing is listening on the port");
        assert!(error.contains(&host), "{error}");
        assert!(error.contains("connecting to"), "{error}");
    }
}
