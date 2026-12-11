//! Static file serving for the Vue SPA.
//!
//! Release builds embed `web/dist`; `--web-dir` serves a development build from
//! disk instead. When neither exists the server answers with a page that says
//! how to build the SPA, because a blank 404 is the least helpful thing a
//! simulator can do.

use std::path::{Component, Path, PathBuf};
use std::sync::Arc;

use axum::body::Body;
use axum::http::{StatusCode, Uri, header};
use axum::response::{Html, IntoResponse, Response};
use rust_embed::RustEmbed;

#[derive(RustEmbed)]
#[folder = "$CARGO_MANIFEST_DIR/../../web/dist"]
struct WebAssets;

/// Where the SPA bytes come from.
#[derive(Debug, Clone)]
pub enum WebSource {
    /// Compiled into the binary.
    Embedded,
    /// Read from a directory, for `vite dev` or an unembedded build.
    Dir(PathBuf),
}

impl WebSource {
    fn read(&self, path: &str) -> Option<(Vec<u8>, String)> {
        match self {
            WebSource::Embedded => {
                let file = WebAssets::get(path)?;
                Some((file.data.into_owned(), path.to_string()))
            }
            WebSource::Dir(root) => {
                let relative = safe_relative(path)?;
                let full = root.join(relative);
                let bytes = std::fs::read(&full).ok()?;
                Some((bytes, path.to_string()))
            }
        }
    }
}

/// Reject absolute paths and `..` so `--web-dir` cannot escape its root.
fn safe_relative(path: &str) -> Option<PathBuf> {
    let path = Path::new(path);
    if path
        .components()
        .all(|component| matches!(component, Component::Normal(_)))
    {
        Some(path.to_path_buf())
    } else {
        None
    }
}

/// Answer a request with the SPA, falling back to `index.html` for routes.
pub async fn serve(web: Arc<WebSource>, uri: Uri) -> Response {
    let requested = uri.path().trim_start_matches('/');
    let requested = if requested.is_empty() {
        "index.html"
    } else {
        requested
    };

    if let Some((bytes, path)) = web.read(requested) {
        return file_response(bytes, &path, requested == "index.html");
    }

    if let Some((bytes, _)) = web.read("index.html") {
        return file_response(bytes, "index.html", true);
    }

    not_built()
}

fn file_response(bytes: Vec<u8>, path: &str, revalidate: bool) -> Response {
    let mime = mime_guess::from_path(path).first_or_octet_stream();
    let cache = if revalidate {
        "no-cache"
    } else {
        "public, max-age=31536000, immutable"
    };
    (
        StatusCode::OK,
        [
            (header::CONTENT_TYPE, mime.as_ref().to_string()),
            (header::CACHE_CONTROL, cache.to_string()),
        ],
        Body::from(bytes),
    )
        .into_response()
}

fn not_built() -> Response {
    const PAGE: &str = r#"<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>robospace · web UI not built</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; min-height: 100vh; display: grid; place-items: center;
         background: #0d1117; color: #e6edf3;
         font: 15px/1.6 ui-sans-serif, system-ui, sans-serif; }
  main { max-width: 42rem; padding: 2rem; }
  h1 { font-size: 1.35rem; margin: 0 0 1rem; }
  code, pre { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
  pre { background: #161b22; border: 1px solid #30363d; border-radius: 8px;
        padding: 1rem; overflow-x: auto; }
  p { color: #9da7b3; }
  a { color: #58a6ff; }
</style></head>
<body><main>
<h1>Web UI not built</h1>
<p>This binary carries no <code>web/dist</code> bundle. Build the SPA, then reload:</p>
<pre>pnpm -C web install
pnpm -C web build</pre>
<p>Or point the server at a development build with
<code>--web-dir web/dist</code>, or run <code>pnpm -C web dev</code> and use its
proxy to this server.</p>
<p>The API is already live: <a href="/api/health">/api/health</a>,
<a href="/api/scene">/api/scene</a>, <a href="/api/snapshot">/api/snapshot</a>.</p>
</main></body></html>"#;
    (
        StatusCode::SERVICE_UNAVAILABLE,
        [(header::CONTENT_TYPE, "text/html; charset=utf-8")],
        Html(PAGE),
    )
        .into_response()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traversal_is_rejected() {
        assert!(safe_relative("assets/app.js").is_some());
        assert!(safe_relative("../Cargo.toml").is_none());
        assert!(safe_relative("assets/../../etc/passwd").is_none());
        assert!(safe_relative("/etc/passwd").is_none());
    }
}
