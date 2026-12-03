use super::*;
use crate::test_support::TestDir;
use axum::{
    extract::Request,
    http::{Method, StatusCode},
    response::IntoResponse,
    routing::get,
};
use std::{
    io::{Read, Write},
    time::Duration,
};

struct Response {
    status: u16,
    headers: String,
    body: String,
}
impl Response {
    fn assert_error(&self, status: u16, code: &str) {
        assert_eq!(self.status, status);
        let value: serde_json::Value = serde_json::from_str(&self.body).unwrap();
        assert_eq!(value["error"], code);
        assert!(!value["message"].as_str().unwrap().is_ascii());
        assert!(self.headers.contains("content-type: application/json"));
        assert!(self.headers.contains("cache-control: no-store"));
        assert!(self.headers.contains("x-content-type-options: nosniff"));
        assert!(self.headers.contains("content-security-policy:"));
        assert!(self.headers.contains("referrer-policy: no-referrer"));
        assert!(
            self.headers
                .contains("cross-origin-opener-policy: same-origin")
        );
        assert!(!self.headers.contains("access-control-allow-origin"));
    }
}
fn request(
    address: SocketAddr,
    method: &str,
    path: &str,
    host: &str,
    headers: &str,
    body: &[u8],
) -> Response {
    let mut stream = std::net::TcpStream::connect(address).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    write!(stream, "{method} {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\nContent-Length: {}\r\n{headers}\r\n", body.len()).unwrap();
    stream.write_all(body).unwrap();
    let mut response = String::new();
    stream.read_to_string(&mut response).unwrap();
    let (headers, body) = response.split_once("\r\n\r\n").unwrap();
    Response {
        status: headers.split_whitespace().nth(1).unwrap().parse().unwrap(),
        headers: headers.to_ascii_lowercase(),
        body: body.into(),
    }
}

fn config(dir: &TestDir) -> ServerConfig {
    let mut config = ServerConfig::new(dir.0.join("data"));
    config.admin_port = 0;
    config.extra_admin_router = Some(
        Router::new().route(
            "/api/admin/test",
            get(|| async { "safe" })
                .post(|request: Request| async move {
                    axum::body::to_bytes(request.into_body(), 8192)
                        .await
                        .unwrap();
                    StatusCode::NO_CONTENT.into_response()
                })
                .put(|| async { StatusCode::NO_CONTENT }),
        ),
    );
    config
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn caller_root_route_is_preserved_without_static_directory() {
    let dir = TestDir::new();
    let mut config = config(&dir);
    config.extra_admin_router = Some(
        config
            .extra_admin_router
            .take()
            .unwrap()
            .route("/", get(|| async { "embedded administration" })),
    );
    let handle = LocalServer::start(config).await.unwrap();
    let address = handle.admin_addr;
    tokio::task::spawn_blocking(move || {
        let response = request(address, "GET", "/", &address.to_string(), "", &[]);
        assert_eq!(response.status, 200);
        assert_eq!(response.body, "embedded administration");
        assert!(response.headers.contains("cache-control: no-store"));
    })
    .await
    .unwrap();
    handle.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn loopback_listener_guards_extra_routes_static_and_removed_routes() {
    let dir = TestDir::new();
    let ui = dir.0.join("ui");
    std::fs::create_dir(&ui).unwrap();
    std::fs::write(ui.join("index.html"), "administration").unwrap();
    let mut config = config(&dir);
    config.admin_ui_dir = Some(ui);
    let handle = LocalServer::start(config).await.unwrap();
    let address = handle.admin_addr;
    assert_eq!(address.ip(), Ipv4Addr::LOCALHOST);
    tokio::task::spawn_blocking(move || {
        let host = address.to_string();
        let valid = format!("X-Mocap-Admin: 1\r\nOrigin: http://{host}\r\n");
        let response = request(address, "GET", "/api/admin/test", &host, &valid, &[]);
        assert_eq!(response.status, 200);
        assert!(response.body.contains("safe"));
        assert!(response.headers.contains("cache-control: no-store"));
        request(
            address,
            "GET",
            "/api/admin/test",
            "example.com",
            &valid,
            &[],
        )
        .assert_error(421, "invalid_host");
        request(address, "GET", "/api/admin/test", &host, "", &[])
            .assert_error(403, "admin_forbidden");
        request(
            address,
            "POST",
            "/api/admin/test",
            &host,
            &valid,
            &[b' '; 8193],
        )
        .assert_error(413, "body_too_large");
        assert!(!response.headers.contains("access-control-allow-origin"));
        assert!(response.headers.contains("x-content-type-options: nosniff"));
        let response = request(address, "GET", "/", &host, "", &[]);
        assert_eq!(response.status, 200);
        assert!(response.body.contains("administration"));
        assert!(response.headers.contains("cache-control: no-store"));
        assert_eq!(
            request(
                address,
                "GET",
                "/api/admin/test",
                "example.com",
                &valid,
                &[]
            )
            .status,
            421
        );
        assert_eq!(
            request(address, "GET", "/api/admin/test", &host, "", &[]).status,
            403
        );
        assert_eq!(
            request(
                address,
                "POST",
                "/api/admin/test",
                &host,
                "X-Mocap-Admin: 1\r\nOrigin: http://example.com\r\n",
                &[]
            )
            .status,
            403
        );
        assert_eq!(
            request(
                address,
                "PUT",
                "/api/admin/test",
                &host,
                "X-Mocap-Admin: 1\r\n",
                &[]
            )
            .status,
            403
        );
        assert_eq!(
            request(address, "PUT", "/api/admin/test", &host, &valid, &[]).status,
            204
        );
        assert_eq!(
            request(
                address,
                "POST",
                "/api/admin/test",
                &host,
                &valid,
                &[b' '; 8193]
            )
            .status,
            413
        );
        for path in [
            "/api/pair/claim",
            "/api/pair/status",
            "/ws/device",
            "/ca.crt",
        ] {
            assert_eq!(
                request(address, "GET", path, &host, &valid, &[]).status,
                404
            );
        }
    })
    .await
    .unwrap();
    handle.stop().await;
    assert!(std::net::TcpStream::connect(address).is_err());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn actual_rate_and_body_timeout_rejections_are_guarded_json() {
    let dir = TestDir::new();
    let mut limited = config(&dir);
    limited.rate_burst = 1;
    limited.rate_per_second = 1;
    let handle = LocalServer::start(limited).await.unwrap();
    let address = handle.admin_addr;
    tokio::task::spawn_blocking(move || {
        let host = address.to_string();
        let valid = "X-Mocap-Admin: 1\r\n";
        assert_eq!(
            request(address, "GET", "/api/admin/test", &host, valid, &[]).status,
            200
        );
        request(address, "GET", "/api/admin/test", &host, valid, &[])
            .assert_error(429, "rate_limited");
    })
    .await
    .unwrap();
    handle.stop().await;
    let handle = LocalServer::start(config(&dir)).await.unwrap();
    let address = handle.admin_addr;
    tokio::task::spawn_blocking(move || {
        let mut stream = std::net::TcpStream::connect(address).unwrap();
        stream.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        write!(stream, "POST /api/admin/test HTTP/1.1\r\nHost: {address}\r\nOrigin: http://{address}\r\nX-Mocap-Admin: 1\r\nConnection: close\r\nContent-Length: 1\r\n\r\n").unwrap();
        let mut bytes = [0u8; 4096];
        // Read once: the client deliberately leaves its declared body incomplete.
        let count = stream.read(&mut bytes).unwrap();
        let response = std::str::from_utf8(&bytes[..count]).unwrap();
        let (headers, body) = response.split_once("\r\n\r\n").unwrap();
        Response { status: headers.split_whitespace().nth(1).unwrap().parse().unwrap(), headers: headers.to_ascii_lowercase(), body: body.into() }.assert_error(408, "body_timeout");
    }).await.unwrap();
    handle.stop().await;
}

#[test]
fn guard_rejects_duplicate_headers_non_loopback_and_limits_rate() {
    let policy = GuardPolicy::new(["127.0.0.1:8787".into()], 2, 1);
    let request = Request::builder()
        .method(Method::GET)
        .uri("/api/admin/test")
        .header("Host", "127.0.0.1:8787")
        .header("X-Mocap-Admin", "1")
        .body(axum::body::Body::empty())
        .unwrap();
    assert_eq!(
        policy.check(&request, "192.0.2.1".parse().unwrap()),
        Err(StatusCode::FORBIDDEN)
    );
    let ip = Ipv4Addr::LOCALHOST.into();
    assert_eq!(policy.check(&request, ip), Ok(()));
    assert_eq!(policy.check(&request, ip), Ok(()));
    assert_eq!(
        policy.check(&request, ip),
        Err(StatusCode::TOO_MANY_REQUESTS)
    );
    let policy = GuardPolicy::new(["127.0.0.1:8787".into()], 2, 1);
    let mut duplicate = request;
    duplicate
        .headers_mut()
        .append("Host", "127.0.0.1:8787".parse().unwrap());
    assert_eq!(
        policy.check(&duplicate, ip),
        Err(StatusCode::MISDIRECTED_REQUEST)
    );
    duplicate.headers_mut().remove("Host");
    duplicate
        .headers_mut()
        .insert("Host", "127.0.0.1:8787".parse().unwrap());
    duplicate
        .headers_mut()
        .append("X-Mocap-Admin", "1".parse().unwrap());
    assert_eq!(policy.check(&duplicate, ip), Err(StatusCode::FORBIDDEN));
}

#[tokio::test]
async fn rejects_overlapping_and_private_static_trees() {
    let dir = TestDir::new();
    let mut overlapping = config(&dir);
    overlapping.admin_ui_dir = Some(dir.0.clone());
    assert!(matches!(
        LocalServer::start(overlapping).await,
        Err(Error::Configuration)
    ));
    let ui = dir.0.join("ui");
    std::fs::create_dir(&ui).unwrap();
    std::fs::create_dir(ui.join("nested")).unwrap();
    for name in [
        "installation.json",
        "devices.json",
        "identity.pkcs8",
        "PRIVATE.KEY",
        ".private-test",
    ] {
        let path = ui.join("nested").join(name);
        std::fs::write(&path, "synthetic").unwrap();
        let mut private = config(&dir);
        private.admin_ui_dir = Some(ui.clone());
        assert!(matches!(
            LocalServer::start(private).await,
            Err(Error::Configuration)
        ));
        std::fs::remove_file(path).unwrap();
    }
}

#[cfg(unix)]
#[tokio::test]
async fn rejects_static_and_private_storage_symlinks() {
    use std::os::unix::fs::symlink;
    let dir = TestDir::new();
    let ui = dir.0.join("ui");
    std::fs::create_dir(&ui).unwrap();
    symlink(dir.0.join("data"), ui.join("linked")).unwrap();
    let mut linked = config(&dir);
    linked.admin_ui_dir = Some(ui);
    assert!(matches!(
        LocalServer::start(linked).await,
        Err(Error::Configuration)
    ));
    let target = dir.0.join("target");
    std::fs::write(&target, "original").unwrap();
    let link = dir.0.join("secret");
    symlink(&target, &link).unwrap();
    assert!(crate::write_private(&link, b"synthetic").is_err());
    assert!(crate::read_private(&link).is_err());
    assert_eq!(std::fs::read(target).unwrap(), b"original");
}
