//! End-to-end tests for the `robospace-agent` binary.
//!
//! The relay itself is covered in-process by `robospace_agent::loopback`; these
//! tests make sure the shipped executable still parses its command line, runs
//! the round trip and reports a missing interface the way the setup guide says.
//! The hardware path (SocketCAN and the IMU serial port) needs the RDK X5 and is
//! not exercised here.

use std::process::{Command, Output};

fn binary() -> &'static str {
    env!("CARGO_BIN_EXE_robospace-agent")
}

fn run(args: &[&str]) -> Output {
    Command::new(binary())
        .args(args)
        .output()
        .unwrap_or_else(|error| panic!("spawning {}: {error}", binary()))
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

#[test]
fn the_loopback_round_trip_runs_as_a_process() {
    let output = run(&["--loopback"]);
    assert!(
        output.status.success(),
        "exit {:?}: {}",
        output.status.code(),
        text(&output.stderr)
    );
    assert!(
        text(&output.stdout).contains("loopback ok"),
        "{}",
        text(&output.stdout)
    );
}

#[test]
fn the_help_names_the_hardware_flags() {
    let output = run(&["--help"]);
    assert!(output.status.success(), "{}", text(&output.stderr));
    let stdout = text(&output.stdout);
    for flag in ["--host", "--can", "--imu", "--baud", "--loopback"] {
        assert!(stdout.contains(flag), "missing {flag} in:\n{stdout}");
    }
}

#[test]
fn an_unknown_flag_is_rejected_with_a_usage_line() {
    let output = run(&["--not-a-flag"]);
    assert_eq!(output.status.code(), Some(2));
    let stderr = text(&output.stderr);
    assert!(stderr.contains("--not-a-flag"), "{stderr}");
    assert!(stderr.contains("Usage"), "{stderr}");
}

#[cfg(target_os = "linux")]
#[test]
fn a_missing_can_interface_is_reported_with_its_name() {
    // The hardware transport opens the interfaces before the relay connects, so
    // the missing name is what the operator sees.
    let output = run(&[
        "--can",
        "robospace-e2e-missing",
        "--imu",
        "none",
        "--host",
        "127.0.0.1:1",
    ]);
    assert_eq!(output.status.code(), Some(2), "{}", text(&output.stderr));
    let stderr = text(&output.stderr);
    assert!(stderr.contains("robospace-e2e-missing"), "{stderr}");
}
