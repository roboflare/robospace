mod paths;

use std::sync::Mutex;

use tauri::Manager;

fn main() {
    let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
    let shutdown_rx = Mutex::new(Some(shutdown_rx));
    let stop = std::sync::Arc::new(Mutex::new(Some(shutdown_tx)));
    let stop_for_exit = std::sync::Arc::clone(&stop);

    tauri::Builder::default()
        .setup(move |app| {
            let resource = app.path().resource_dir().ok();
            let config = paths::resolve_config(resource.as_deref());
            let web = paths::resolve_web(resource.as_deref());
            if !config.is_file() {
                return Err(format!("missing system config {}", config.display()).into());
            }
            if !web.join("index.html").is_file() {
                return Err(format!("missing web build {}", web.display()).into());
            }
            let shutdown = shutdown_rx
                .lock()
                .expect("shutdown")
                .take()
                .expect("shutdown once");
            let url = serve(config, web, shutdown)?;
            tauri::WebviewWindowBuilder::new(app, "main", tauri::WebviewUrl::External(url))
                .title("robospace")
                .inner_size(1280.0, 800.0)
                .build()?;
            Ok(())
        })
        .build(tauri::generate_context!())
        .expect("start robospace desktop")
        .run(move |_app, event| {
            if matches!(
                event,
                tauri::RunEvent::ExitRequested { .. } | tauri::RunEvent::Exit
            ) {
                if let Some(sender) = stop_for_exit.lock().expect("stop").take() {
                    let _ = sender.send(());
                }
            }
        });
}

fn serve(
    config: std::path::PathBuf,
    web: std::path::PathBuf,
    shutdown: tokio::sync::oneshot::Receiver<()>,
) -> anyhow::Result<url::Url> {
    let (boot_tx, boot_rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let runtime = match tokio::runtime::Runtime::new() {
            Ok(runtime) => runtime,
            Err(error) => {
                let _ = boot_tx.send(Err(error.to_string()));
                return;
            }
        };
        runtime.block_on(async move {
            let listener = match tokio::net::TcpListener::bind(("127.0.0.1", 0)).await {
                Ok(listener) => listener,
                Err(error) => {
                    let _ = boot_tx.send(Err(error.to_string()));
                    return;
                }
            };
            let port = match listener.local_addr() {
                Ok(address) => address.port(),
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
