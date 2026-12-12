//! End-to-end tests that drive the compiled `robospace` binary.
//!
//! The unit and contract tests step the engine in-process. These tests start the
//! real executable and use the surfaces a user does: HTTP and WebSocket for
//! `serve`, files on disk for `record`/`replay`/`bench`, a PTY for `sim up`, and
//! the TCP relay socket for `sim up --mode tcp`. A failure here means the wiring
//! between two crates broke, which no unit test can see.
//!
//! They need the pinned bundle, like the integration tests in `robospace-core`,
//! and skip with an explanation when it is missing. `ROBOSPACE_E2E_REQUIRED=1`
//! turns that skip into a failure, so CI cannot pass without running the suite.
//!
//! Every run pins `--backend kinematic`: the suite checks the plumbing, and the
//! MuJoCo backend is covered by `cargo test --features mujoco`.

use std::io::{BufRead, BufReader, Read};
use std::net::TcpStream;
use std::path::Path;
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use futures_util::StreamExt;
use robospace_core::bus::tcp::{read_message, write_message};
use robospace_core::bus::{RELAY_VERSION, RelayMessage};
use robospace_core::record::MAGIC;
use robospace_core::{JOINT_COUNT, SCHEMA_VERSION};
use serde_json::{Value, json};

/// How long a process gets to print its readiness line.
const STARTUP: Duration = Duration::from_secs(60);
/// How long a run that does real work gets to finish.
const RUN: Duration = Duration::from_secs(120);

fn binary() -> &'static str {
    env!("CARGO_BIN_EXE_robospace")
}

/// True when the pinned bundle is installed; false means "skip this test".
fn bundle_installed() -> bool {
    use robospace_core::assets::{AssetLayout, ModelSelection};

    AssetLayout::discover()
        .verify(ModelSelection::Default, false)
        .map(|report| report.is_ok())
        .unwrap_or(false)
}

/// Skip, unless CI asked for the suite to be mandatory.
fn require_bundle() -> bool {
    if bundle_installed() {
        return true;
    }
    assert!(
        std::env::var_os("ROBOSPACE_E2E_REQUIRED").is_none(),
        "ROBOSPACE_E2E_REQUIRED is set but no verified bundle is installed; \
         run `robospace assets fetch rpo` first"
    );
    eprintln!("skipping: no verified asset bundle; run `robospace assets fetch rpo` first");
    false
}

/// A spawned `robospace` process, its working directory and its output.
struct App {
    child: Child,
    dir: tempfile::TempDir,
    stdout: Receiver<String>,
    stderr: Receiver<String>,
    seen: Vec<String>,
    errors: Vec<String>,
}

impl App {
    fn start(args: &[&str]) -> Self {
        Self::start_with(args, &[])
    }

    fn start_with(args: &[&str], envs: &[(&str, &str)]) -> Self {
        let dir = tempfile::tempdir().expect("a temporary working directory");
        let mut child = Command::new(binary())
            .args(args)
            .current_dir(dir.path())
            // The tests read machine-readable output; keep the log noise down.
            .env("RUST_LOG", "error")
            .envs(envs.iter().copied())
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap_or_else(|error| panic!("spawning {}: {error}", binary()));
        let stdout = read_lines(child.stdout.take().expect("piped stdout"));
        let stderr = read_lines(child.stderr.take().expect("piped stderr"));
        Self {
            child,
            dir,
            stdout,
            stderr,
            seen: Vec::new(),
            errors: Vec::new(),
        }
    }

    fn dir(&self) -> &Path {
        self.dir.path()
    }

    /// Wait for a stdout line containing `needle` and return it.
    fn wait_for_line(&mut self, needle: &str) -> String {
        let deadline = Instant::now() + STARTUP;
        loop {
            if let Some(line) = self.seen.iter().find(|line| line.contains(needle)) {
                return line.clone();
            }
            match self.stdout.recv_timeout(Duration::from_millis(50)) {
                Ok(line) => self.seen.push(line),
                Err(RecvTimeoutError::Timeout) => {
                    if let Some(status) = self.child.try_wait().expect("polling the child") {
                        panic!(
                            "`robospace` exited with {status} before printing {needle:?}\n\
                             stdout:\n{}\nstderr:\n{}",
                            self.seen.join("\n"),
                            self.stderr_text(),
                        );
                    }
                    assert!(
                        Instant::now() < deadline,
                        "no line containing {needle:?} within {STARTUP:?}\nstdout:\n{}\nstderr:\n{}",
                        self.seen.join("\n"),
                        self.stderr_text(),
                    );
                }
                Err(RecvTimeoutError::Disconnected) => {
                    // The pipe closed; the process is on its way out and the
                    // deadline below reports what it printed.
                    thread::sleep(Duration::from_millis(20));
                }
            }
        }
    }

    /// Wait for the process to exit on its own.
    fn wait(&mut self) -> ExitStatus {
        self.wait_within(RUN)
    }

    fn wait_within(&mut self, timeout: Duration) -> ExitStatus {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(status) = self.child.try_wait().expect("polling the child") {
                // Collect until the reader threads hang up, so an assertion on
                // the output sees every line the process wrote.
                self.finish_output();
                return status;
            }
            if Instant::now() >= deadline {
                let _ = self.child.kill();
                let _ = self.child.wait();
                panic!(
                    "`robospace` did not exit within {timeout:?}\nstdout:\n{}\nstderr:\n{}",
                    self.stdout_text(),
                    self.stderr_text(),
                );
            }
            thread::sleep(Duration::from_millis(20));
        }
    }

    fn finish_output(&mut self) {
        while let Ok(line) = self.stdout.recv_timeout(Duration::from_secs(5)) {
            self.seen.push(line);
        }
        while let Ok(line) = self.stderr.recv_timeout(Duration::from_secs(5)) {
            self.errors.push(line);
        }
    }

    fn stdout_text(&mut self) -> String {
        self.drain();
        self.seen.join("\n")
    }

    fn stderr_text(&mut self) -> String {
        self.drain_errors();
        self.errors.join("\n")
    }

    /// The JSON document printed on stdout, skipping any progress lines before it.
    ///
    /// Progress lines can contain `[` or `{` (the relay announcement lists the
    /// CAN interfaces), so the document starts at a line that is exactly the
    /// opening brace: every `--json` report is pretty-printed.
    fn json(&mut self) -> Value {
        let text = self.stdout_text();
        let lines: Vec<&str> = text.lines().collect();
        let start = lines
            .iter()
            .position(|line| *line == "{" || *line == "[")
            .unwrap_or_else(|| panic!("no JSON on stdout:\n{text}"));
        let body = lines[start..].join("\n");
        serde_json::from_str(&body)
            .unwrap_or_else(|error| panic!("stdout is not JSON ({error}):\n{text}"))
    }

    fn drain(&mut self) {
        while let Ok(line) = self.stdout.try_recv() {
            self.seen.push(line);
        }
    }

    fn drain_errors(&mut self) {
        while let Ok(line) = self.stderr.try_recv() {
            self.errors.push(line);
        }
    }
}

impl Drop for App {
    fn drop(&mut self) {
        if matches!(self.child.try_wait(), Ok(None)) {
            let _ = self.child.kill();
        }
        let _ = self.child.wait();
    }
}

fn read_lines<R: Read + Send + 'static>(pipe: R) -> Receiver<String> {
    let (sender, receiver) = mpsc::channel();
    thread::spawn(move || {
        for line in BufReader::new(pipe).lines().map_while(Result::ok) {
            if sender.send(line).is_err() {
                break;
            }
        }
    });
    receiver
}

/// The URL printed by `serve`, e.g. `http://127.0.0.1:46508`.
///
/// With a token the line ends in `?token=<token>`, which is for the browser;
/// the tests talk to the API without it unless they are checking the guard.
fn url_in(line: &str) -> String {
    let start = line
        .find("http://")
        .unwrap_or_else(|| panic!("no URL in {line:?}"));
    let url = line[start..]
        .split_whitespace()
        .next()
        .expect("a URL token");
    url.split('?')
        .next()
        .expect("a URL without a query")
        .to_string()
}

/// The relay address printed by `sim up --mode tcp`.
fn relay_address(line: &str) -> String {
    let start = line
        .find("--host ")
        .unwrap_or_else(|| panic!("no `--host` in {line:?}"))
        + "--host ".len();
    line[start..].trim_end_matches('`').trim().to_string()
}

fn get(url: &str) -> (u16, String) {
    match ureq::get(url).call() {
        Ok(response) => (
            response.status(),
            response.into_string().unwrap_or_default(),
        ),
        Err(ureq::Error::Status(status, response)) => {
            (status, response.into_string().unwrap_or_default())
        }
        Err(error) => panic!("GET {url}: {error}"),
    }
}

fn get_json(url: &str) -> (u16, Value) {
    let (status, body) = get(url);
    let value = serde_json::from_str(&body).unwrap_or_else(|error| {
        panic!("GET {url} answered {status} with non-JSON ({error}):\n{body}")
    });
    (status, value)
}

fn get_json_with_token(url: &str, token: &str) -> (u16, Value) {
    match ureq::get(url)
        .set("Authorization", &format!("Bearer {token}"))
        .call()
    {
        Ok(response) => {
            let status = response.status();
            let body = response.into_string().unwrap_or_default();
            (status, serde_json::from_str(&body).unwrap_or(Value::Null))
        }
        Err(ureq::Error::Status(status, response)) => {
            (status, response.into_string().unwrap_or_default().into())
        }
        Err(error) => panic!("GET {url}: {error}"),
    }
}

fn get_bytes(url: &str) -> (u16, Vec<u8>) {
    let mut body = Vec::new();
    match ureq::get(url).call() {
        Ok(response) => {
            let status = response.status();
            let _ = response.into_reader().read_to_end(&mut body);
            (status, body)
        }
        Err(ureq::Error::Status(status, response)) => {
            let _ = response.into_reader().read_to_end(&mut body);
            (status, body)
        }
        Err(error) => panic!("GET {url}: {error}"),
    }
}

fn post_json(url: &str, body: &Value) -> u16 {
    match ureq::post(url)
        .set("Content-Type", "application/json")
        .send_string(&body.to_string())
    {
        Ok(response) => response.status(),
        Err(ureq::Error::Status(status, _)) => status,
        Err(error) => panic!("POST {url}: {error}"),
    }
}

/// Poll `/api/snapshot` until `predicate` holds.
fn wait_for_snapshot(base: &str, what: &str, predicate: impl Fn(&Value) -> bool) -> Value {
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        if let Ok(response) = ureq::get(&format!("{base}/api/snapshot")).call() {
            if response.status() == 200 {
                let body = response.into_string().expect("the snapshot body");
                let snapshot: Value = serde_json::from_str(&body).expect("a snapshot on the wire");
                if predicate(&snapshot) {
                    return snapshot;
                }
            }
        }
        assert!(
            Instant::now() < deadline,
            "the snapshot never showed {what}"
        );
        thread::sleep(Duration::from_millis(20));
    }
}

/// The arguments every `serve` test uses to stay on loopback and off zenoh.
fn serve_args<'a>(extra: &[&'a str]) -> Vec<&'a str> {
    let mut args = vec![
        "serve",
        "--host",
        "127.0.0.1",
        "--port",
        "0",
        "--scenario",
        "stand",
        "--backend",
        "kinematic",
        "--rtf",
        "1",
        "--publish-hz",
        "100",
        "--no-ros",
    ];
    args.extend_from_slice(extra);
    args
}

#[test]
fn serve_answers_every_documented_route() {
    if !require_bundle() {
        return;
    }

    // `--web-dir` is read per request, so the shell can appear after startup.
    let mut app = App::start(&serve_args(&["--web-dir", "web"]));
    let base = url_in(&app.wait_for_line("web UI"));
    std::fs::create_dir_all(app.dir().join("web")).unwrap();
    std::fs::write(app.dir().join("web/index.html"), "<html>shell</html>").unwrap();

    let (status, health) = get_json(&format!("{base}/api/health"));
    assert_eq!(status, 200);
    assert_eq!(health["ok"], true);
    assert_eq!(health["schema"], SCHEMA_VERSION);
    assert_eq!(health["backend"], "kinematic");
    assert_eq!(health["scenario"], "stand");
    assert_eq!(health["token_required"], false);
    assert_eq!(health["assets"]["description"], true);
    assert!(
        health["assets"]["fallback_model"].is_string(),
        "the bundle has the official fallback: {health}"
    );

    let (status, scene) = get_json(&format!("{base}/api/scene"));
    assert_eq!(status, 200);
    assert_eq!(scene["schema"], SCHEMA_VERSION);
    assert!(
        scene["robot"]
            .as_str()
            .is_some_and(|robot| !robot.is_empty()),
        "the scene names the robot: {scene}"
    );
    assert_eq!(scene["base_link"], "base_link");
    assert!(
        scene["links"]
            .as_array()
            .is_some_and(|links| !links.is_empty()),
        "the scene carries the links: {scene}"
    );
    assert!(
        scene["meshes"]
            .as_array()
            .is_some_and(|meshes| !meshes.is_empty()),
        "the scene carries the meshes: {scene}"
    );
    assert!(
        scene["joints"]
            .as_array()
            .is_some_and(|joints| joints.len() >= JOINT_COUNT),
        "the scene carries every joint: {scene}"
    );

    let (status, config) = get_json(&format!("{base}/api/config"));
    assert_eq!(status, 200);
    assert!(config["sim"]["rate_hz"].as_u64().is_some(), "{config}");
    assert!(config["web"]["port"].as_u64().is_some(), "{config}");

    let first = wait_for_snapshot(&base, "a running engine", |snapshot| {
        snapshot["running"] == true
    });
    assert_eq!(first["scenario"], "stand");
    assert_eq!(
        first["joints"]["position"].as_array().map(Vec::len),
        Some(JOINT_COUNT)
    );
    // The kinematic base is solved from foot FK, not pinned to zero: both feet
    // must sit on the ground instead of being buried under the terrain.
    let height = first["base"]["pose"]["position"][2]
        .as_f64()
        .expect("a base height");
    assert!((0.70..=0.80).contains(&height), "base height {height}");
    let second = wait_for_snapshot(&base, "a newer tick", |snapshot| {
        snapshot["seq"].as_u64() > first["seq"].as_u64()
    });
    assert!(second["sim_time"].as_f64().unwrap() > 0.0);

    // A paused host still answers, with `paused` set.
    assert_eq!(
        post_json(
            &format!("{base}/api/command"),
            &json!({"type": "scenario", "action": "pause", "name": null}),
        ),
        200
    );
    wait_for_snapshot(&base, "the pause", |snapshot| snapshot["paused"] == true);
    assert_eq!(
        post_json(
            &format!("{base}/api/command"),
            &json!({"type": "scenario", "action": "resume", "name": null}),
        ),
        200
    );
    wait_for_snapshot(&base, "the resume", |snapshot| snapshot["paused"] == false);

    // A pinned mesh is served byte for byte; a name that does not match the
    // pinned path is not.
    let mesh = scene["meshes"][0]["url"].as_str().expect("a mesh URL");
    let (status, bytes) = get_bytes(&format!("{base}{mesh}"));
    assert_eq!(status, 200, "{mesh}");
    assert!(!bytes.is_empty(), "{mesh}");
    let (prefix, _) = mesh.rsplit_once('/').expect("a file name in the URL");
    let (status, _) = get_bytes(&format!("{base}{prefix}/nope.stl"));
    assert_eq!(status, 404, "{prefix}/nope.stl");

    // The SPA fallback serves the shell for client-side routes.
    let (status, shell) = get(&format!("{base}/walk/omni"));
    assert_eq!(status, 200);
    assert_eq!(shell, "<html>shell</html>");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn the_snapshot_stream_pushes_over_the_websocket() {
    if !require_bundle() {
        return;
    }

    let mut app = App::start(&serve_args(&[]));
    let base = url_in(&app.wait_for_line("web UI"));
    let url = format!("{}/api/stream", base.replacen("http://", "ws://", 1));

    let (mut socket, response) = tokio_tungstenite::connect_async(&url)
        .await
        .expect("the WebSocket upgrade");
    assert_eq!(response.status().as_u16(), 101, "the upgrade is accepted");

    let mut sequence = Vec::new();
    while sequence.len() < 3 {
        let message = tokio::time::timeout(Duration::from_secs(20), socket.next())
            .await
            .expect("a snapshot within twenty seconds")
            .expect("the stream stays open")
            .expect("a WebSocket frame");
        if let tokio_tungstenite::tungstenite::Message::Text(text) = message {
            let message: Value =
                serde_json::from_str(text.as_str()).expect("a message on the wire");
            assert_eq!(message["type"], "snapshot", "{message}");
            assert_eq!(message["schema"], SCHEMA_VERSION);
            let height = message["data"]["base"]["pose"]["position"][2]
                .as_f64()
                .expect("a streamed base height");
            assert!((0.70..=0.80).contains(&height), "base height {height}");
            sequence.push(
                message["data"]["seq"]
                    .as_u64()
                    .unwrap_or_else(|| panic!("a sequence number: {message}")),
            );
        }
    }
    assert!(
        sequence.windows(2).all(|pair| pair[1] > pair[0]),
        "the stream is monotonic: {sequence:?}"
    );
}

#[test]
fn a_token_guards_the_api_off_loopback() {
    if !require_bundle() {
        return;
    }

    // A public listener without a token is refused before the engine starts.
    let mut refused = App::start(&["serve", "--host", "0.0.0.0", "--port", "0", "--no-ros"]);
    let status = refused.wait();
    assert_eq!(status.code(), Some(2));
    let errors = refused.stderr_text();
    assert!(errors.contains("token"), "{errors}");

    // With a token every API route needs it, but the shell stays public.
    let mut app = App::start(&serve_args(&["--token", "s3cret", "--web-dir", "web"]));
    let base = url_in(&app.wait_for_line("web UI"));
    std::fs::create_dir_all(app.dir().join("web")).unwrap();
    std::fs::write(app.dir().join("web/index.html"), "<html>shell</html>").unwrap();

    let (status, _) = get(&format!("{base}/api/health"));
    assert_eq!(status, 401);
    let (status, health) = get_json_with_token(&format!("{base}/api/health"), "s3cret");
    assert_eq!(status, 200, "{health}");
    assert_eq!(health["token_required"], true);
    let (status, shell) = get(&format!("{base}/"));
    assert_eq!(status, 200);
    assert_eq!(shell, "<html>shell</html>");
}

#[test]
fn a_recorded_run_replays_through_the_cli() {
    if !require_bundle() {
        return;
    }

    let mut record = App::start(&[
        "record",
        "runs/stand.rosrec",
        "--scenario",
        "stand",
        "--duration",
        "1",
        "--rtf",
        "0",
        "--backend",
        "kinematic",
        "--json",
    ]);
    let status = record.wait();
    assert_eq!(status.code(), Some(0), "{}", record.stderr_text());
    let report = record.json();
    assert_eq!(report["scenario"], "stand");
    assert_eq!(report["fell"], false);

    let path = record.dir().join("runs/stand.rosrec");
    let bytes = std::fs::read(&path).expect("the recording file");
    assert_eq!(&bytes[..MAGIC.len()], &MAGIC, "the recording magic");
    assert!(
        bytes.len() > MAGIC.len() + 4,
        "the header follows the magic"
    );

    let path = path.to_str().expect("a UTF-8 path").to_string();
    let mut replay = App::start(&["replay", path.as_str(), "--json"]);
    assert_eq!(replay.wait().code(), Some(0), "{}", replay.stderr_text());
    let header = replay.json();
    assert_eq!(header["scenario"], "stand");
    assert_eq!(header["backend"], "kinematic");
    assert_eq!(header["joint_count"], JOINT_COUNT);
    assert_eq!(header["schema"], SCHEMA_VERSION);

    // `--trace` prints one line per recorded tick.
    let mut trace = App::start(&["replay", path.as_str(), "--trace"]);
    assert_eq!(trace.wait().code(), Some(0), "{}", trace.stderr_text());
    let lines = trace.stdout_text();
    assert!(lines.contains("t 0.0010"), "{lines}");
    assert!(
        lines.contains("t 1.0000"),
        "the last tick is traced: {lines}"
    );
}

#[cfg(unix)]
#[test]
fn sim_up_exports_the_imu_over_a_pty() {
    if !require_bundle() {
        return;
    }

    let mut app = App::start(&[
        "sim",
        "up",
        "--mode",
        "pty",
        "--duration",
        "1",
        "--rtf",
        "0",
        "--backend",
        "kinematic",
        "--json",
        "--config-out",
        "override.yaml",
    ]);
    let status = app.wait();
    assert_eq!(status.code(), Some(0), "{}", app.stderr_text());
    let summary = app.json();
    assert_eq!(summary["mode"], "pty");
    assert_eq!(summary["motors"], JOINT_COUNT);
    assert!(summary["imu_tx"].as_u64().unwrap_or(0) > 0, "{summary}");
    let imu = summary["imu_interface"]
        .as_str()
        .expect("the PTY path in the summary");
    // Linux allocates `/dev/pts/N`; macOS uses `/dev/ttysN`. The node is gone
    // once the master closes at exit, so only the name is checked.
    assert!(imu.starts_with("/dev/"), "{imu}");

    let written = std::fs::read_to_string(app.dir().join("override.yaml")).expect("the override");
    assert!(written.contains(imu), "{written}");
    assert!(written.contains("baudrate: 921600"), "{written}");
}

#[test]
fn sim_up_relays_to_the_agent_over_tcp() {
    if !require_bundle() {
        return;
    }

    let mut app = App::start(&[
        "sim",
        "up",
        "--mode",
        "tcp",
        "--bind",
        "127.0.0.1:0",
        "--duration",
        "1",
        "--rtf",
        "0",
        "--backend",
        "kinematic",
        "--json",
    ]);
    let address = relay_address(&app.wait_for_line("waiting for"));

    let mut stream = TcpStream::connect(&address).expect("connecting to the relay");
    stream
        .set_read_timeout(Some(Duration::from_secs(20)))
        .unwrap();
    write_message(
        &mut stream,
        &RelayMessage::Hello {
            version: RELAY_VERSION,
            can: vec!["can0".to_string(), "can1".to_string()],
            imu: None,
        },
    )
    .expect("sending the hello");
    write_message(&mut stream, &RelayMessage::Ping { seq: 7 }).expect("sending a ping");
    // The simulator also sends motor feedback on this socket, so look for the
    // pong among the frames rather than assuming it comes first.
    let mut pong = false;
    for _ in 0..500 {
        match read_message(&mut stream).expect("reading the reply") {
            Some(RelayMessage::Pong { seq: 7 }) => {
                pong = true;
                break;
            }
            Some(_) => continue,
            None => break,
        }
    }
    assert!(pong, "the relay answers a ping");

    let status = app.wait();
    assert_eq!(status.code(), Some(0), "{}", app.stderr_text());
    let summary = app.json();
    assert_eq!(summary["mode"], "tcp");
    assert_eq!(summary["imu_interface"], Value::Null);
    let stdout = app.stdout_text();
    assert!(stdout.contains("agent speaks relay v1"), "{stdout}");
}

#[test]
fn sim_up_stops_when_the_agent_disconnects() {
    if !require_bundle() {
        return;
    }

    let mut app = App::start(&[
        "sim",
        "up",
        "--mode",
        "tcp",
        "--bind",
        "127.0.0.1:0",
        "--duration",
        "0",
        "--rtf",
        "1",
        "--backend",
        "kinematic",
    ]);
    let address = relay_address(&app.wait_for_line("waiting for"));
    let stream = TcpStream::connect(&address).expect("connecting to the relay");
    drop(stream);

    let status = app.wait();
    let output = format!(
        "status: {status:?}\nstdout:\n{}\nstderr:\n{}",
        app.stdout_text(),
        app.stderr_text()
    );
    assert_eq!(
        status.code(),
        Some(2),
        "a lost agent is a failure\n{output}"
    );
    assert!(output.contains("agent disconnected"), "{output}");
}

#[test]
fn a_benchmark_writes_the_json_and_csv_reports() {
    if !require_bundle() {
        return;
    }

    // The default expectations file lives in the checkout, not in the temp cwd.
    let expectations = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../bench/expectations.yaml");
    let mut app = App::start(&[
        "bench",
        "--velocities",
        "0.3",
        "--terrains",
        "flat",
        "--seeds",
        "1",
        "--duration",
        "1",
        "--out",
        "bench.json",
        "--csv",
        "bench.csv",
        "--expectations",
        expectations.to_str().expect("a UTF-8 path"),
    ]);
    let status = app.wait();

    let report: Value = serde_json::from_str(
        &std::fs::read_to_string(app.dir().join("bench.json")).expect("bench.json"),
    )
    .expect("the report is JSON");
    assert_eq!(report["schema"], SCHEMA_VERSION);
    assert_eq!(report["scenario"], "walk-straight");
    let cases = report["cases"].as_array().expect("one case");
    assert_eq!(cases.len(), 1);
    assert_eq!(cases[0]["velocity"], 0.3);
    assert_eq!(cases[0]["terrain"], "flat");
    assert_eq!(cases[0]["seed"], 0);

    let csv = std::fs::read_to_string(app.dir().join("bench.csv")).expect("bench.csv");
    assert!(
        csv.starts_with("scenario,velocity,terrain,seed,fell,distance_m"),
        "{csv}"
    );
    assert_eq!(csv.lines().count(), 2, "a header and one case: {csv}");

    // The exit code is the gate verdict, so it must agree with the report.
    let passed = cases[0]["fell"] == false
        && cases[0]["error"].is_null()
        && report["expectations"]
            .as_array()
            .expect("the gates")
            .iter()
            .all(|gate| gate["ok"] == true);
    assert_eq!(
        status.code(),
        Some(if passed { 0 } else { 1 }),
        "the exit code follows the gates\n{}",
        app.stderr_text()
    );
}

#[test]
fn the_doctor_boards_and_assets_subcommands_report_the_environment() {
    if !require_bundle() {
        return;
    }

    let mut doctor = App::start(&["doctor", "--json"]);
    assert_eq!(doctor.wait().code(), Some(0), "{}", doctor.stderr_text());
    let report = doctor.json();
    assert_eq!(report["fail"], 0, "{report}");
    assert!(
        report["checks"]
            .as_array()
            .expect("the checks")
            .iter()
            .any(|check| check["name"] == "assets" && check["status"] == "ok"),
        "{report}"
    );

    let mut boards = App::start(&["boards", "--json"]);
    assert_eq!(boards.wait().code(), Some(0));
    let boards = boards.json();
    let ids: Vec<&str> = boards
        .as_array()
        .expect("a board array")
        .iter()
        .filter_map(|board| board["id"].as_str())
        .collect();
    assert!(ids.contains(&"rdk_x5"), "{ids:?}");
    assert!(ids.contains(&"tri_one"), "{ids:?}");

    let mut assets = App::start(&["assets", "status", "--json"]);
    assert_eq!(assets.wait().code(), Some(0));
    let status = assets.json();
    let active = status["active"].as_str().expect("an active bundle");
    assert!(Path::new(active).is_dir(), "{active}");
    assert!(status["fallback_model"].is_string(), "{status}");
}

#[test]
fn a_rejected_command_line_says_what_to_do() {
    if !require_bundle() {
        return;
    }

    let mut scenario = App::start(&["sim", "run", "--scenario", "nope"]);
    assert_eq!(scenario.wait().code(), Some(2));
    let errors = scenario.stderr_text();
    assert!(errors.contains("nope"), "{errors}");
    assert!(errors.contains("walk-straight"), "{errors}");

    let mut topic = App::start(&["sim", "up", "--mode", "topic", "--config-out", "x.yaml"]);
    assert_eq!(topic.wait().code(), Some(2));
    let errors = topic.stderr_text();
    assert!(errors.contains("topic mode exports no device"), "{errors}");
}

/// True when a window server is reachable, i.e. the desktop app can open.
fn display_available() -> bool {
    ["DISPLAY", "WAYLAND_DISPLAY"]
        .iter()
        .any(|name| std::env::var_os(name).is_some_and(|value| !value.is_empty()))
}

/// Count bright robot pixels in the lower half of the 3D viewport.
///
/// A base pinned at z=0 left this region completely dark even though the torso
/// rendered, so it is a cheap regression guard for grounded feet.
fn lower_body_bright_pixels(bytes: &[u8]) -> usize {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("a PNG header");
    let mut buffer = vec![0; reader.output_buffer_size().expect("a frame buffer")];
    let info = reader.next_frame(&mut buffer).expect("a PNG frame");
    assert_eq!(info.color_type, png::ColorType::Rgba, "8-bit RGBA");
    assert_eq!(info.bit_depth, png::BitDepth::Eight);
    let (width, height) = (info.width as usize, info.height as usize);

    let mut bright = 0;
    for y in (height * 3 / 5..height * 17 / 20).step_by(2) {
        for x in (width * 43 / 100..width * 60 / 100).step_by(2) {
            let at = (y * width + x) * 4;
            let (r, g, b) = (buffer[at], buffer[at + 1], buffer[at + 2]);
            if r.min(g).min(b) > 120 {
                bright += 1;
            }
        }
    }
    bright
}

/// The desktop window renders a real frame and exits.
///
/// `ROBOSPACE_GUI_SCREENSHOT` asks the app to draw forty frames, read the
/// window back and close, which is the only way to assert on GPU output without
/// a pointer or a compositor-specific capture tool. A headless CI runs this
/// under `xvfb-run` with a software Vulkan driver.
#[cfg(feature = "gui")]
#[test]
fn the_desktop_window_renders_a_frame() {
    if !require_bundle() {
        return;
    }
    if !display_available() {
        assert!(
            std::env::var_os("ROBOSPACE_E2E_REQUIRED").is_none(),
            "ROBOSPACE_E2E_REQUIRED is set but no DISPLAY or WAYLAND_DISPLAY is available; \
             run the suite under `xvfb-run -a`"
        );
        eprintln!("skipping: the desktop window needs DISPLAY or WAYLAND_DISPLAY");
        return;
    }

    let mut app = App::start_with(
        &[
            "gui",
            "--scenario",
            "stand",
            "--backend",
            "kinematic",
            "--no-ros",
        ],
        &[
            ("ROBOSPACE_GUI_SCREENSHOT", "frame.png"),
            // The screenshot line is logged at info; the harness sets error.
            ("RUST_LOG", "info"),
        ],
    );
    let status = app.wait_within(Duration::from_secs(240));
    assert_eq!(status.code(), Some(0), "{}", app.stderr_text());
    assert!(
        app.stderr_text().contains("screenshot written"),
        "{}",
        app.stderr_text()
    );

    let bytes = std::fs::read(app.dir().join("frame.png")).expect("the screenshot file");
    let mut reader = png::Decoder::new(std::io::Cursor::new(&bytes))
        .read_info()
        .expect("a PNG header");
    let mut buffer = vec![0; reader.output_buffer_size().expect("a frame buffer")];
    let info = reader.next_frame(&mut buffer).expect("a PNG frame");
    assert_eq!(info.color_type, png::ColorType::Rgba, "8-bit RGBA");
    assert_eq!(info.bit_depth, png::BitDepth::Eight);
    let (width, height) = (info.width as usize, info.height as usize);
    assert!(width >= 800 && height >= 600, "{width}x{height}");

    let pixel = |x: usize, y: usize| {
        let at = (y * width + x) * 4;
        (buffer[at], buffer[at + 1], buffer[at + 2])
    };
    // A blank or black frame would have a handful of colours; the panels, the
    // gradient background and the robot produce hundreds.
    let mut colours = std::collections::HashSet::new();
    for y in (0..height).step_by(4) {
        for x in (0..width).step_by(4) {
            colours.insert(pixel(x, y));
        }
    }
    assert!(colours.len() > 64, "only {} colours", colours.len());

    // The centre of the window is the 3D viewport; the robot is the only bright
    // object there, so a few hundred light pixels prove it was drawn.
    let mut bright = 0;
    for y in (height / 4..3 * height / 4).step_by(2) {
        for x in (width / 3..2 * width / 3).step_by(2) {
            let (r, g, b) = pixel(x, y);
            if r.min(g).min(b) > 120 {
                bright += 1;
            }
        }
    }
    assert!(
        bright > 200,
        "the viewport is empty ({bright} bright pixels)"
    );

    // A fixed base at z=0 buried both legs under the opaque ground: the lower
    // half of the robot had zero bright pixels even though the torso rendered.
    let lower_bright = lower_body_bright_pixels(&bytes);
    assert!(
        lower_bright > 500,
        "the robot's legs are missing ({lower_bright} bright pixels in the lower viewport)"
    );
}

/// Walking needs a physical base: the kinematic backend can only ground the
/// feet, while the MuJoCo base actually follows the policy's centre of mass.
#[cfg(feature = "mujoco")]
#[test]
fn the_desktop_walk_views_keep_both_feet_on_the_ground() {
    if !require_bundle() {
        return;
    }
    if !display_available() {
        assert!(
            std::env::var_os("ROBOSPACE_E2E_REQUIRED").is_none(),
            "ROBOSPACE_E2E_REQUIRED is set but no DISPLAY or WAYLAND_DISPLAY is available; \
             run the suite under `xvfb-run -a`"
        );
        eprintln!("skipping: the desktop window needs DISPLAY or WAYLAND_DISPLAY");
        return;
    }

    for scenario in ["walk-straight", "walk-turn"] {
        let mut app = App::start_with(
            &[
                "gui",
                "--scenario",
                scenario,
                "--backend",
                "mujoco",
                "--no-ros",
            ],
            &[
                ("ROBOSPACE_GUI_SCREENSHOT", "frame.png"),
                ("RUST_LOG", "info"),
            ],
        );
        let status = app.wait_within(Duration::from_secs(240));
        assert_eq!(status.code(), Some(0), "{scenario}: {}", app.stderr_text());

        let errors = app.stderr_text();
        assert!(!errors.contains("policy error"), "{scenario}: {errors}");
        assert!(
            !errors.contains("outside its range"),
            "{scenario}: {errors}"
        );
        assert!(
            errors.contains("screenshot written"),
            "{scenario}: {errors}"
        );

        let bytes = std::fs::read(app.dir().join("frame.png"))
            .unwrap_or_else(|error| panic!("{scenario} screenshot: {error}"));
        let lower_bright = lower_body_bright_pixels(&bytes);
        assert!(
            lower_bright > 500,
            "{scenario}: the robot's legs are missing ({lower_bright} bright pixels)"
        );
    }
}
