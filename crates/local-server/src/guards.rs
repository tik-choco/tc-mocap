//! Request guards for the loopback administration listener.
use axum::{
    Json,
    body::{Body, to_bytes},
    extract::{ConnectInfo, Request, State},
    http::{Method, StatusCode, header},
    middleware::Next,
    response::{IntoResponse, Response},
};
use std::{
    collections::{HashMap, HashSet},
    net::{IpAddr, SocketAddr},
    sync::{Arc, Mutex},
    time::Instant,
};

/// Security policy for one listener; entries are exact authorities including ports.
#[derive(Clone)]
pub struct GuardPolicy {
    hosts: HashSet<String>,
    capacity: f64,
    refill: f64,
    buckets: Arc<Mutex<HashMap<IpAddr, Bucket>>>,
    avatar_upload: Arc<tokio::sync::Semaphore>,
}
struct Bucket {
    tokens: f64,
    updated: Instant,
}

impl GuardPolicy {
    /// Create a policy with a per-IP token bucket.
    pub fn new(hosts: impl IntoIterator<Item = String>, burst: u32, per_second: u32) -> Self {
        Self {
            hosts: hosts.into_iter().map(|s| s.to_ascii_lowercase()).collect(),
            capacity: burst as f64,
            refill: per_second as f64,
            buckets: Arc::new(Mutex::new(HashMap::new())),
            avatar_upload: Arc::new(tokio::sync::Semaphore::new(1)),
        }
    }
    pub(crate) fn check(&self, request: &Request, remote: IpAddr) -> Result<(), StatusCode> {
        if !remote.is_loopback() {
            return Err(StatusCode::FORBIDDEN);
        }
        let hosts = request.headers().get_all(header::HOST);
        if hosts.iter().count() != 1 {
            return Err(StatusCode::MISDIRECTED_REQUEST);
        }
        let host = hosts
            .iter()
            .next()
            .and_then(|v| v.to_str().ok())
            .ok_or(StatusCode::MISDIRECTED_REQUEST)?
            .to_ascii_lowercase();
        if !self.hosts.contains(&host) {
            return Err(StatusCode::MISDIRECTED_REQUEST);
        }
        if request.uri().path().starts_with("/api/") {
            let admin = request.headers().get_all("x-mocap-admin");
            if admin.iter().count() != 1
                || admin.iter().next().and_then(|v| v.to_str().ok()) != Some("1")
            {
                return Err(StatusCode::FORBIDDEN);
            }
        }
        if !matches!(
            *request.method(),
            Method::GET | Method::HEAD | Method::OPTIONS
        ) {
            let origins = request.headers().get_all(header::ORIGIN);
            let expected = format!("http://{host}");
            if origins.iter().count() != 1
                || origins.iter().next().and_then(|v| v.to_str().ok()) != Some(expected.as_str())
            {
                return Err(StatusCode::FORBIDDEN);
            }
        }
        if !self.take(remote) {
            return Err(StatusCode::TOO_MANY_REQUESTS);
        }
        Ok(())
    }
    pub(crate) fn take(&self, ip: IpAddr) -> bool {
        let now = Instant::now();
        let mut buckets = self.buckets.lock().expect("rate-limit mutex poisoned");
        if buckets.len() >= 4096 && !buckets.contains_key(&ip) {
            buckets.retain(|_, b| now.duration_since(b.updated).as_secs() < 120);
            if buckets.len() >= 4096 {
                return false;
            }
        }
        let b = buckets.entry(ip).or_insert(Bucket {
            tokens: self.capacity,
            updated: now,
        });
        b.tokens = (b.tokens + now.duration_since(b.updated).as_secs_f64() * self.refill)
            .min(self.capacity);
        b.updated = now;
        if b.tokens < 1.0 {
            false
        } else {
            b.tokens -= 1.0;
            true
        }
    }
}

const API_BODY_LIMIT: usize = 8 * 1024;
const AVATAR_BODY_LIMIT: usize = 128 * 1024 * 1024;

/// Apply guards, request limits, and security headers including rejection responses.
pub async fn enforce(State(policy): State<GuardPolicy>, request: Request, next: Next) -> Response {
    let remote = request
        .extensions()
        .get::<ConnectInfo<SocketAddr>>()
        .map(|c| c.0.ip());
    let api = request.uri().path().starts_with("/api/");
    let avatar_upload =
        request.method() == Method::PUT && request.uri().path() == "/api/admin/avatar";
    let response = match remote
        .and_then(|ip| policy.check(&request, ip).err())
        .or_else(|| remote.is_none().then_some(StatusCode::FORBIDDEN))
    {
        Some(status) => rejection(status),
        None if api => {
            let limit = if avatar_upload {
                AVATAR_BODY_LIMIT
            } else {
                API_BODY_LIMIT
            };
            let declared_too_large = request
                .headers()
                .get(header::CONTENT_LENGTH)
                .and_then(|value| value.to_str().ok())
                .and_then(|value| value.parse::<u64>().ok())
                .is_some_and(|length| length > limit as u64);
            // Bound aggregate memory while accepting the larger upload body.
            let _permit = if avatar_upload && !declared_too_large {
                match policy.avatar_upload.try_acquire() {
                    Ok(permit) => Some(permit),
                    Err(_) => return secure(rejection(StatusCode::SERVICE_UNAVAILABLE)),
                }
            } else {
                None
            };
            let (parts, body) = request.into_parts();
            let timeout = std::time::Duration::from_secs(if avatar_upload { 120 } else { 5 });
            match if declared_too_large {
                Err(StatusCode::PAYLOAD_TOO_LARGE)
            } else {
                limited_body(body, limit, timeout).await
            } {
                Ok(bytes) => {
                    next.run(Request::from_parts(parts, Body::from(bytes)))
                        .await
                }
                Err(StatusCode::PAYLOAD_TOO_LARGE) if avatar_upload => avatar_too_large(),
                Err(status) => rejection(status),
            }
        }
        None => next.run(request).await,
    };
    secure(response)
}

async fn limited_body(
    body: Body,
    limit: usize,
    timeout: std::time::Duration,
) -> Result<axum::body::Bytes, StatusCode> {
    tokio::time::timeout(timeout, to_bytes(body, limit))
        .await
        .map_err(|_| StatusCode::REQUEST_TIMEOUT)?
        .map_err(|_| StatusCode::PAYLOAD_TOO_LARGE)
}

fn avatar_too_large() -> Response {
    (
        StatusCode::PAYLOAD_TOO_LARGE,
        Json(
            serde_json::json!({"error":"too_large", "message":"VRMは128 MiB以下にしてください。"}),
        ),
    )
        .into_response()
}

fn rejection(status: StatusCode) -> Response {
    let (error, message) = match status {
        StatusCode::MISDIRECTED_REQUEST => ("invalid_host", "管理画面の接続先が正しくありません。"),
        StatusCode::FORBIDDEN => (
            "admin_forbidden",
            "管理操作の認証または接続元を確認してください。",
        ),
        StatusCode::TOO_MANY_REQUESTS => (
            "rate_limited",
            "要求が多すぎます。少し待って再試行してください。",
        ),
        StatusCode::SERVICE_UNAVAILABLE => {
            ("busy", "アップロード中です。少し待って再試行してください。")
        }
        StatusCode::PAYLOAD_TOO_LARGE => ("body_too_large", "要求本文は8 KiB以下にしてください。"),
        StatusCode::REQUEST_TIMEOUT => ("body_timeout", "要求本文の受信が時間切れになりました。"),
        _ => ("request_rejected", "要求を受け付けられませんでした。"),
    };
    (
        status,
        Json(serde_json::json!({"error": error, "message": message})),
    )
        .into_response()
}

pub(crate) fn secure(mut response: Response) -> Response {
    let h = response.headers_mut();
    h.insert("content-security-policy", header::HeaderValue::from_static("default-src 'self'; script-src 'self' 'wasm-unsafe-eval'; worker-src 'self' blob:; connect-src 'self' blob:; img-src 'self' blob: data:; style-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'"));
    h.insert(
        "x-content-type-options",
        header::HeaderValue::from_static("nosniff"),
    );
    h.insert(
        "referrer-policy",
        header::HeaderValue::from_static("no-referrer"),
    );
    h.insert(
        "cross-origin-opener-policy",
        header::HeaderValue::from_static("same-origin"),
    );
    h.insert(
        header::CACHE_CONTROL,
        header::HeaderValue::from_static("no-store"),
    );
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn every_guard_rejection_has_safe_json_and_security_headers() {
        for (status, code) in [
            (StatusCode::MISDIRECTED_REQUEST, "invalid_host"),
            (StatusCode::FORBIDDEN, "admin_forbidden"),
            (StatusCode::TOO_MANY_REQUESTS, "rate_limited"),
            (StatusCode::SERVICE_UNAVAILABLE, "busy"),
            (StatusCode::PAYLOAD_TOO_LARGE, "body_too_large"),
            (StatusCode::REQUEST_TIMEOUT, "body_timeout"),
        ] {
            let response = secure(rejection(status));
            assert_eq!(response.status(), status);
            let headers = response.headers();
            assert_eq!(headers[header::CONTENT_TYPE], "application/json");
            assert_eq!(headers[header::CACHE_CONTROL], "no-store");
            assert_eq!(headers["x-content-type-options"], "nosniff");
            assert_eq!(headers["referrer-policy"], "no-referrer");
            assert_eq!(headers["cross-origin-opener-policy"], "same-origin");
            assert_eq!(
                headers["content-security-policy"],
                "default-src 'self'; script-src 'self' 'wasm-unsafe-eval'; worker-src 'self' blob:; connect-src 'self' blob:; img-src 'self' blob: data:; style-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'"
            );
            assert!(!headers.contains_key("access-control-allow-origin"));
            let bytes = to_bytes(response.into_body(), 1024).await.unwrap();
            let value: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(value.as_object().unwrap().len(), 2);
            assert_eq!(value["error"], code);
            assert!(!value["message"].as_str().unwrap().is_ascii());
        }
    }

    #[tokio::test]
    async fn body_limit_applies_even_without_a_declared_length() {
        let bytes = limited_body(Body::from("1234"), 4, std::time::Duration::from_secs(1)).await;
        assert_eq!(bytes.unwrap(), "1234");
        let bytes = limited_body(Body::from("12345"), 4, std::time::Duration::from_secs(1)).await;
        assert_eq!(bytes.unwrap_err(), StatusCode::PAYLOAD_TOO_LARGE);
    }
}
