mod paths;

use std::path::{Path, PathBuf};
use std::sync::Mutex;

use tauri::Manager;

fn main() {
    run();
}

fn run() {
    launch_app();
}

#[cfg(not(test))]
fn launch_app() {
    launch(tauri::Builder::default(), tauri::generate_context!());
}

#[cfg(test)]
fn launch_app() {
    launch(
        tauri::test::mock_builder(),
        tauri::test::mock_context(tauri::test::noop_assets()),
    );
}

fn launch<R: tauri::Runtime>(builder: tauri::Builder<R>, context: tauri::Context<R>) {
    let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
    let shutdown_rx = Mutex::new(Some(shutdown_rx));
    let stop = std::sync::Arc::new(Mutex::new(Some(shutdown_tx)));
    let stop_for_exit = std::sync::Arc::clone(&stop);

    let app = builder
        .setup(move |app| {
            let resource = app.path().resource_dir().ok();
            let config = paths::resolve_config(resource.as_deref());
            let web = paths::resolve_web(resource.as_deref());
            check_bundle(&config, &web)?;
            let shutdown = shutdown_rx
                .lock()
                .expect("shutdown")
                .take()
                .expect("shutdown once");
            let url = serve(config, web, shutdown)?;
            tauri::WebviewWindowBuilder::new(app, "main", tauri::WebviewUrl::External(url))
                .title("RoboSpace")
                .inner_size(1280.0, 800.0)
                .build()?;
            Ok(())
        })
        .build(context)
        .expect("start robospace desktop");
    #[cfg(test)]
    let _ = CLOSE_AFTER_READY
        .with(std::cell::Cell::get)
        .then(|| close_mock_window(&app));
    app.run(move |_app, event| {
        if matches!(
            event,
            tauri::RunEvent::ExitRequested { .. } | tauri::RunEvent::Exit
        ) {
            request_stop(&stop_for_exit);
        }
    });
}

#[cfg(test)]
fn close_mock_window<R: tauri::Runtime>(app: &tauri::App<R>) {
    let handle = app.handle().clone();
    std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(250));
        let _ = handle
            .get_webview_window("main")
            .map(|window| window.close());
    });
}

fn check_bundle(config: &Path, web: &Path) -> Result<(), String> {
    if !config.is_file() {
        return Err(format!("missing system config {}", config.display()));
    }
    if !web.join("index.html").is_file() {
        return Err(format!("missing web build {}", web.display()));
    }
    Ok(())
}

fn request_stop(stop: &Mutex<Option<tokio::sync::oneshot::Sender<()>>>) {
    if let Some(sender) = stop.lock().expect("stop").take() {
        let _ = sender.send(());
    }
}

fn bind_host() -> String {
    #[cfg(test)]
    if let Some(host) = BIND_HOST.with(|slot| slot.borrow().clone()) {
        return host;
    }
    "127.0.0.1".into()
}

fn make_runtime() -> std::io::Result<tokio::runtime::Runtime> {
    #[cfg(test)]
    if FAIL_RUNTIME.load(std::sync::atomic::Ordering::Relaxed) {
        return Err(std::io::Error::other("runtime"));
    }
    tokio::runtime::Runtime::new()
}

fn listener_port(listener: &tokio::net::TcpListener) -> std::io::Result<u16> {
    #[cfg(test)]
    if FAIL_LOCAL_ADDR.load(std::sync::atomic::Ordering::Relaxed) {
        return Err(std::io::Error::other("local_addr"));
    }
    listener.local_addr().map(|address| address.port())
}

#[cfg(test)]
thread_local! {
    static BIND_HOST: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
    static CLOSE_AFTER_READY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
static FAIL_RUNTIME: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
#[cfg(test)]
static FAIL_LOCAL_ADDR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
#[cfg(test)]
static SERVE_LOCK: Mutex<()> = Mutex::new(());

fn serve(
    config: PathBuf,
    web: PathBuf,
    shutdown: tokio::sync::oneshot::Receiver<()>,
) -> anyhow::Result<url::Url> {
    let (boot_tx, boot_rx) = std::sync::mpsc::channel();
    let host = bind_host();
    std::thread::spawn(move || {
        let runtime = match make_runtime() {
            Ok(runtime) => runtime,
            Err(error) => {
                let _ = boot_tx.send(Err(error.to_string()));
                return;
            }
        };
        runtime.block_on(async move {
            let listener = match tokio::net::TcpListener::bind((host.as_str(), 0)).await {
                Ok(listener) => listener,
                Err(error) => {
                    let _ = boot_tx.send(Err(error.to_string()));
                    return;
                }
            };
            let port = match listener_port(&listener) {
                Ok(port) => port,
                Err(error) => {
                    let _ = boot_tx.send(Err(error.to_string()));
                    return;
                }
            };
            let _ = boot_tx.send(Ok(format!("http://127.0.0.1:{port}/")));
            let _ = robospace_server::serve_listener(listener, config, web, async move {
                let _ = shutdown.await;
            })
            .await;
        });
    });
    let url = boot_rx
        .recv()
        .expect("server thread")
        .map_err(anyhow::Error::msg)?;
    Ok(url.parse()?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::io::{Read, Write};
    use std::time::Duration;

    fn temp(name: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "robospace-desktop-main-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .expect("clock")
                .as_nanos()
        ));
        fs::create_dir_all(&path).expect("temp");
        path
    }

    #[test]
    fn bundle_checks_and_stop_cover_both_arms() {
        let root = temp("bundle");
        let missing = check_bundle(&root.join("no.yaml"), &root).unwrap_err();
        assert!(missing.contains("missing system config"));
        let config = root.join("default.yaml");
        fs::write(&config, b"system: test\n").unwrap();
        let missing_web = check_bundle(&config, &root).unwrap_err();
        assert!(missing_web.contains("missing web build"));
        fs::write(root.join("index.html"), b"<html></html>").unwrap();
        check_bundle(&config, &root).unwrap();

        let (tx, rx) = tokio::sync::oneshot::channel();
        let stop = Mutex::new(Some(tx));
        request_stop(&stop);
        request_stop(&stop);
        assert!(rx.blocking_recv().is_ok());
    }

    #[test]
    fn serve_opens_health_and_stops() {
        let _lock = SERVE_LOCK.lock().expect("serve lock");
        let config = paths::resolve_config(None);
        let web = paths::resolve_web(None);
        check_bundle(&config, &web).expect("repo bundle");
        let (tx, rx) = tokio::sync::oneshot::channel();
        let url = serve(config, web, rx).expect("serve");
        let host = format!("{}:{}", url.host_str().unwrap(), url.port().unwrap());
        let mut stream = std::net::TcpStream::connect(&host).expect("connect");
        stream
            .write_all(b"GET /api/health HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
            .unwrap();
        let mut body = String::new();
        let _ = stream.read_to_string(&mut body);
        assert!(body.contains("200"), "{body}");
        tx.send(()).unwrap();
        std::thread::sleep(Duration::from_millis(40));
    }

    #[test]
    fn serve_reports_a_bad_bind_address() {
        let _lock = SERVE_LOCK.lock().expect("serve lock");
        BIND_HOST.with(|slot| *slot.borrow_mut() = Some("not-an-address".into()));
        let (_tx, rx) = tokio::sync::oneshot::channel();
        let error = serve(paths::resolve_config(None), paths::resolve_web(None), rx).unwrap_err();
        assert!(!error.to_string().is_empty());
        BIND_HOST.with(|slot| *slot.borrow_mut() = None);
    }

    #[test]
    fn serve_reports_runtime_and_local_addr_failures() {
        let _lock = SERVE_LOCK.lock().expect("serve lock");
        FAIL_RUNTIME.store(true, std::sync::atomic::Ordering::Relaxed);
        let (_tx, rx) = tokio::sync::oneshot::channel();
        let error = serve(paths::resolve_config(None), paths::resolve_web(None), rx).unwrap_err();
        assert!(error.to_string().contains("runtime"), "{error}");
        FAIL_RUNTIME.store(false, std::sync::atomic::Ordering::Relaxed);

        FAIL_LOCAL_ADDR.store(true, std::sync::atomic::Ordering::Relaxed);
        let (_tx, rx) = tokio::sync::oneshot::channel();
        let error = serve(paths::resolve_config(None), paths::resolve_web(None), rx).unwrap_err();
        assert!(error.to_string().contains("local_addr"), "{error}");
        FAIL_LOCAL_ADDR.store(false, std::sync::atomic::Ordering::Relaxed);
    }

    #[test]
    fn mock_main_opens_the_window_and_stops() {
        let _lock = SERVE_LOCK.lock().expect("serve lock");
        CLOSE_AFTER_READY.with(|flag| flag.set(true));
        main();
        CLOSE_AFTER_READY.with(|flag| flag.set(false));
    }
}
