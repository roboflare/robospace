//! HTTP downloads for pinned assets and the guest image.
//!
//! `ureq` is built without reading the proxy environment itself. A shell that
//! can reach GitHub only through `HTTPS_PROXY` otherwise fails with
//! "Network is unreachable". Loopback stays direct so tests and local servers
//! are not sent to that proxy.

use std::io;
use std::net::{SocketAddr, ToSocketAddrs};

pub fn get(url: &str) -> ureq::Request {
    let mut builder = ureq::AgentBuilder::new().resolver(resolve_ipv4_first);
    if let Some(proxy) = proxy_for(url) {
        builder = builder.proxy(proxy);
    }
    builder.build().get(url)
}

fn resolve_ipv4_first(netloc: &str) -> io::Result<Vec<SocketAddr>> {
    let mut addresses = Vec::new();
    for address in netloc.to_socket_addrs()? {
        addresses.push(address);
    }
    addresses.sort_by_key(SocketAddr::is_ipv6);
    Ok(addresses)
}

fn proxy_for(url: &str) -> Option<ureq::Proxy> {
    let host = host_of(url)?;
    if bypassed(host) {
        return None;
    }
    for name in [
        "ALL_PROXY",
        "all_proxy",
        "HTTPS_PROXY",
        "https_proxy",
        "HTTP_PROXY",
        "http_proxy",
    ] {
        let Ok(value) = std::env::var(name) else {
            continue;
        };
        if value.is_empty() {
            continue;
        }
        if let Ok(proxy) = ureq::Proxy::new(value) {
            return Some(proxy);
        }
    }
    None
}

fn bypassed(host: &str) -> bool {
    let list = std::env::var("NO_PROXY")
        .or_else(|_| std::env::var("no_proxy"))
        .unwrap_or_default();
    bypassed_with(host, &list)
}

fn bypassed_with(host: &str, no_proxy: &str) -> bool {
    let host = host.trim_matches(['[', ']']).to_ascii_lowercase();
    if host == "localhost" || host == "127.0.0.1" || host == "::1" {
        return true;
    }
    no_proxy
        .split(',')
        .map(str::trim)
        .filter(|entry| !entry.is_empty())
        .any(|entry| {
            if entry == "*" {
                return true;
            }
            let entry = entry.trim_start_matches('.').to_ascii_lowercase();
            host == entry || host.ends_with(&format!(".{entry}"))
        })
}

fn host_of(url: &str) -> Option<&str> {
    let authority = url
        .split_once("://")?
        .1
        .split(['/', '?', '#'])
        .next()
        .unwrap_or("");
    let authority = authority
        .rsplit_once('@')
        .map(|(_, host)| host)
        .unwrap_or(authority);
    if let Some(host) = authority.strip_prefix('[') {
        return host.split(']').next();
    }
    authority.split(':').next().filter(|host| !host.is_empty())
}

#[cfg(test)]
static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[cfg(test)]
mod tests {
    use super::*;

    fn restore_env(saved: &[(&str, Option<std::ffi::OsString>)]) {
        for (name, value) in saved {
            match value {
                Some(value) => std::env::set_var(name, value),
                None => std::env::remove_var(name),
            }
        }
    }

    #[test]
    fn loopback_and_no_proxy_skip_the_proxy() {
        let list = "example.com,.githubusercontent.com";
        assert!(bypassed_with("localhost", ""));
        assert!(bypassed_with("127.0.0.1", ""));
        assert!(bypassed_with("::1", ""));
        assert!(bypassed_with("example.com", list));
        assert!(bypassed_with("raw.githubusercontent.com", list));
        assert!(!bypassed_with("github.com", list));
        assert!(bypassed_with("github.com", "*"));
    }

    #[test]
    fn host_is_taken_from_the_url() {
        assert_eq!(
            host_of("https://raw.githubusercontent.com/a/b"),
            Some("raw.githubusercontent.com")
        );
        assert_eq!(host_of("http://127.0.0.1:9/file"), Some("127.0.0.1"));
        assert_eq!(
            host_of("http://user:pass@example.com:8443/x"),
            Some("example.com")
        );
        assert_eq!(host_of("not a url"), None);
        assert_eq!(host_of("http://[::1]:9/file"), Some("::1"));
        assert_eq!(host_of("http:///no-host"), None);
        assert!(proxy_for("not a url").is_none());
        assert!(proxy_for("http://127.0.0.1:9/file").is_none());
        let _lock = ENV_LOCK.lock().unwrap_or_else(|poison| poison.into_inner());
        std::env::remove_var("https_proxy");
        let saved = ["HTTPS_PROXY", "https_proxy"].map(|name| (name, std::env::var_os(name)));
        std::env::set_var("HTTPS_PROXY", "http://127.0.0.1:9");
        assert!(proxy_for("https://raw.githubusercontent.com/LICENSE").is_some());
        let _ = get("https://raw.githubusercontent.com/LICENSE");
        restore_env(&saved);
    }

    #[test]
    fn proxy_env_covers_empty_invalid_and_direct_paths() {
        let _lock = ENV_LOCK.lock().unwrap_or_else(|poison| poison.into_inner());
        let saved = [
            "ALL_PROXY",
            "all_proxy",
            "HTTPS_PROXY",
            "https_proxy",
            "HTTP_PROXY",
            "http_proxy",
            "NO_PROXY",
            "no_proxy",
        ]
        .map(|name| (name, std::env::var_os(name)));
        for (name, _) in &saved {
            std::env::remove_var(name);
        }
        assert!(proxy_for("https://example.com/file").is_none());
        std::env::set_var("ALL_PROXY", "");
        std::env::set_var("HTTPS_PROXY", "://bad");
        std::env::set_var("HTTP_PROXY", "http://127.0.0.1:9");
        assert!(proxy_for("https://example.com/file").is_some());
        let _ = get("https://example.com/file");
        std::env::remove_var("NO_PROXY");
        std::env::set_var("no_proxy", "example.com");
        assert!(bypassed("example.com"));
        restore_env(&saved);
        restore_env(&[(
            "ROBOSPACE_HTTP_RESTORE",
            Some(std::ffi::OsString::from("kept")),
        )]);
        restore_env(&[("ROBOSPACE_HTTP_RESTORE", None)]);
    }

    #[test]
    fn ipv4_is_tried_before_ipv6() {
        let mut addresses = resolve_ipv4_first("localhost:9").unwrap();
        addresses.extend(resolve_ipv4_first("[::1]:9").unwrap());
        let mut seen_v6 = false;
        for address in addresses {
            if address.is_ipv6() {
                seen_v6 = true;
            } else {
                assert!(!seen_v6);
            }
        }
        assert!(seen_v6);
        assert!(resolve_ipv4_first("").is_err());
    }

    #[test]
    fn poisoned_env_lock_still_runs_the_proxy_checks() {
        let poisoned = std::panic::catch_unwind(|| {
            let _guard = ENV_LOCK.lock().expect("env lock");
            panic!("poison env lock");
        });
        assert!(poisoned.is_err());
        let _lock = ENV_LOCK.lock().unwrap_or_else(|poison| poison.into_inner());
        drop(_lock);
        proxy_env_covers_empty_invalid_and_direct_paths();
        host_is_taken_from_the_url();
    }
}
