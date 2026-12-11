//! Bearer-token authentication for the HTTP and WebSocket APIs.
//!
//! The default listener is loopback-only and needs no token: the browser is
//! the only client and the OS already keeps other machines out. As soon as the
//! socket is reachable from the network the token becomes mandatory, because
//! `POST /api/command` drives a robot.

use std::net::IpAddr;

/// Token policy for one server instance.
#[derive(Debug, Clone, Default)]
pub struct Auth {
    token: Option<String>,
}

impl Auth {
    /// `None` or an empty string disables authentication.
    pub fn new(token: Option<String>) -> Self {
        Self {
            token: token.filter(|token| !token.is_empty()),
        }
    }

    /// True when a token was configured.
    pub fn is_required(&self) -> bool {
        self.token.is_some()
    }

    /// Check an `Authorization: Bearer <token>` header.
    pub fn check_bearer(&self, header: Option<&str>) -> bool {
        let Some(token) = &self.token else {
            return true;
        };
        header
            .and_then(|value| value.strip_prefix("Bearer "))
            .is_some_and(|candidate| constant_time_eq(candidate.trim(), token))
    }

    /// Check a `?token=` query parameter, the only form a browser can use for
    /// a WebSocket handshake.
    pub fn check_query(&self, token: Option<&str>) -> bool {
        match (&self.token, token) {
            (None, _) => true,
            (Some(expected), Some(candidate)) => constant_time_eq(candidate, expected),
            (Some(_), None) => false,
        }
    }
}

/// Compare two strings without leaking where they first differ.
///
/// The length difference is folded into the accumulator instead of returning
/// early, so an attacker learns only the length of the token, which the
/// protocol already exposes.
pub fn constant_time_eq(left: &str, right: &str) -> bool {
    let left = left.as_bytes();
    let right = right.as_bytes();
    let mut diff = (left.len() ^ right.len()) as u8;
    for index in 0..left.len().max(right.len()) {
        let a = left.get(index).copied().unwrap_or(0);
        let b = right.get(index).copied().unwrap_or(0);
        diff |= a ^ b;
    }
    diff == 0
}

/// True for `localhost` and any loopback IP literal.
pub fn is_loopback(host: &str) -> bool {
    if host.eq_ignore_ascii_case("localhost") {
        return true;
    }
    host.parse::<IpAddr>().is_ok_and(|ip| ip.is_loopback())
}

/// Refuse to expose the API without a token.
pub fn validate_listener(host: &str, token: Option<&str>) -> Result<(), String> {
    let has_token = token.is_some_and(|token| !token.is_empty());
    if is_loopback(host) || has_token {
        return Ok(());
    }
    Err(format!(
        "refusing to listen on {host} without a token: `POST /api/command` drives the robot, so a \
         non-loopback listener needs `--token` (or a token in `web.token`)"
    ))
}

/// Extract one query parameter without pulling in a form decoder.
pub fn query_param<'a>(query: Option<&'a str>, name: &str) -> Option<&'a str> {
    query?
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find(|(key, _)| *key == name)
        .map(|(_, value)| value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_token_is_required_off_loopback() {
        assert!(validate_listener("127.0.0.1", None).is_ok());
        assert!(validate_listener("localhost", None).is_ok());
        assert!(validate_listener("::1", None).is_ok());
        assert!(validate_listener("0.0.0.0", None).is_err());
        assert!(validate_listener("192.168.1.20", None).is_err());
        assert!(validate_listener("0.0.0.0", Some("secret")).is_ok());
        assert!(validate_listener("0.0.0.0", Some("")).is_err());
    }

    #[test]
    fn bearer_and_query_tokens_are_checked() {
        let auth = Auth::new(Some("s3cret".into()));
        assert!(auth.check_bearer(Some("Bearer s3cret")));
        assert!(!auth.check_bearer(Some("Bearer s3cre")));
        assert!(!auth.check_bearer(Some("s3cret")));
        assert!(!auth.check_bearer(None));
        assert!(auth.check_query(Some("s3cret")));
        assert!(!auth.check_query(Some("S3cret")));
        assert!(!auth.check_query(None));

        let open = Auth::new(None);
        assert!(!open.is_required());
        assert!(open.check_bearer(None));
        assert!(open.check_query(None));
    }

    #[test]
    fn comparison_is_exact() {
        assert!(constant_time_eq("", ""));
        assert!(constant_time_eq("abc", "abc"));
        assert!(!constant_time_eq("abc", "abd"));
        assert!(!constant_time_eq("abc", "abcd"));
        assert!(!constant_time_eq("abcd", "abc"));
    }

    #[test]
    fn query_parameters_are_extracted() {
        assert_eq!(query_param(Some("a=1&token=x"), "token"), Some("x"));
        assert_eq!(query_param(Some("token="), "token"), Some(""));
        assert_eq!(query_param(Some("token"), "token"), None);
        assert_eq!(query_param(None, "token"), None);
    }
}
