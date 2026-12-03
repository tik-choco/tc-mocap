//! Local OSCQuery metadata, mDNS advertisement, and expiring destination discovery.

use crate::{AddressPolicy, BridgeError, OscTarget, network::local_ip};
use axum::{
    Json, Router,
    extract::{OriginalUri, State},
    http::{HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
};
use mdns_sd::{
    DaemonEvent, IfKind, Receiver, ResolvedService, ServiceDaemon, ServiceEvent, ServiceInfo,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    future::Future,
    net::{IpAddr, Ipv4Addr, SocketAddr},
    time::Duration,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpListener, TcpSocket},
    time::{Instant, timeout},
};

const JSON_SERVICE: &str = "_oscjson._tcp.local.";
const UDP_SERVICE: &str = "_osc._udp.local.";
const MAX_RESPONSE: usize = 65536;
const REFRESH: Duration = Duration::from_secs(2);
const LEASE: Duration = Duration::from_secs(5);

/// OSCQuery HOST_INFO metadata (never contains live poses).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HostInfo {
    /// Remote application name, used only as a discovery hint.
    #[serde(rename = "NAME")]
    pub name: String,
    /// Numeric OSC destination IP.
    #[serde(rename = "OSC_IP")]
    pub osc_ip: IpAddr,
    /// Actual OSC destination port.
    #[serde(rename = "OSC_PORT")]
    pub osc_port: u16,
    /// Only UDP is supported.
    #[serde(rename = "OSC_TRANSPORT")]
    pub osc_transport: String,
    /// Optional OSCQuery capability flags.
    #[serde(rename = "EXTENSIONS", default)]
    pub extensions: BTreeMap<String, bool>,
}

impl HostInfo {
    /// Validate transport and destination against the caller's local address policy.
    pub fn target(&self, policy: &AddressPolicy) -> Result<SocketAddr, BridgeError> {
        if self.name.is_empty() || self.name.len() > 128 || self.osc_transport != "UDP" {
            return Err(BridgeError::InvalidHttp);
        }
        let address = SocketAddr::new(self.osc_ip, self.osc_port);
        if !policy.permits(address) {
            return Err(BridgeError::AddressRejected);
        }
        Ok(address)
    }
}

/// Parse numeric HOST_INFO without DNS lookup or external fallback.
pub fn parse_host_info(bytes: &[u8], policy: &AddressPolicy) -> Result<HostInfo, BridgeError> {
    if bytes.len() > MAX_RESPONSE {
        return Err(BridgeError::InvalidHttp);
    }
    let info: HostInfo = serde_json::from_slice(bytes).map_err(|_| BridgeError::InvalidHttp)?;
    info.target(policy)?;
    Ok(info)
}

/// Build the head/wrist subscription tree; no VALUE fields expose received data.
pub fn address_tree() -> Value {
    let mut devices = serde_json::Map::new();
    for device in ["head", "leftwrist", "rightwrist"] {
        let path = format!("/tracking/vrsystem/{device}");
        devices.insert(
            device.into(),
            json!({
                "FULL_PATH": path, "CONTENTS": {"pose": {
                    "FULL_PATH": format!("{path}/pose"), "TYPE": "ffffff", "ACCESS": 2,
                    "DESCRIPTION": "VR device pose input"
                }}
            }),
        );
    }
    json!({"FULL_PATH": "/", "CONTENTS": {"tracking": {
        "FULL_PATH": "/tracking", "CONTENTS": {"vrsystem": {
            "FULL_PATH": "/tracking/vrsystem", "CONTENTS": devices
        }}
    }}})
}

/// Explicit HTTP and multicast interface configuration.
#[derive(Clone)]
pub struct ServiceConfig {
    /// Concrete HTTP bind IP and port (zero selects a free port).
    pub http_bind: SocketAddr,
    /// Already-bound OSC receiver endpoint advertised to clients.
    pub receive_addr: SocketAddr,
    /// Explicit multicast interface selector; no automatic LAN expansion.
    pub mdns_interface: IpAddr,
    /// Neutral local instance label without personal or hardware identifiers.
    pub instance_name: String,
}

impl ServiceConfig {
    /// Default PCVR configuration on loopback, with an ephemeral HTTP port.
    pub fn loopback(receive_addr: SocketAddr) -> Self {
        let ip = if receive_addr.is_ipv4() {
            IpAddr::V4(Ipv4Addr::LOCALHOST)
        } else {
            IpAddr::V6(std::net::Ipv6Addr::LOCALHOST)
        };
        Self {
            http_bind: SocketAddr::new(ip, 0),
            receive_addr,
            mdns_interface: ip,
            instance_name: "tc-mocap".into(),
        }
    }
}

#[derive(Clone)]
struct HttpState {
    host_info: HostInfo,
    bind: SocketAddr,
}

async fn query(
    State(state): State<HttpState>,
    OriginalUri(uri): OriginalUri,
    headers: HeaderMap,
) -> Response {
    let expected = state.bind.to_string();
    let host_ok = headers
        .get("host")
        .and_then(|v| v.to_str().ok())
        .is_some_and(|host| {
            host == expected
                || (state.bind.ip().is_loopback()
                    && host == format!("localhost:{}", state.bind.port()))
        });
    if !host_ok || headers.contains_key("origin") {
        return StatusCode::FORBIDDEN.into_response();
    }
    if uri.path() == "/" && uri.query() == Some("HOST_INFO") {
        return Json(state.host_info).into_response();
    }
    if uri.query().is_some() {
        return StatusCode::BAD_REQUEST.into_response();
    }
    let tree = address_tree();
    let mut node = &tree;
    for segment in uri.path().split('/').filter(|part| !part.is_empty()) {
        let Some(child) = node
            .get("CONTENTS")
            .and_then(|contents| contents.get(segment))
        else {
            return StatusCode::NOT_FOUND.into_response();
        };
        node = child;
    }
    Json(node.clone()).into_response()
}

/// Bound OSCQuery HTTP server. Keep its advertisement alive while serving.
pub struct OscQueryService {
    listener: TcpListener,
    config: ServiceConfig,
    state: HttpState,
}

impl OscQueryService {
    /// Bind only loopback or a concrete caller-selected local interface.
    pub async fn bind(config: ServiceConfig) -> Result<Self, BridgeError> {
        if !local_ip(config.http_bind.ip())
            || !local_ip(config.mdns_interface)
            || !local_ip(config.receive_addr.ip())
            || config.receive_addr.port() == 0
            || config.instance_name.is_empty()
            || config.instance_name.len() > 48
            || !config
                .instance_name
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-')
        {
            return Err(BridgeError::Configuration);
        }
        let listener = TcpListener::bind(config.http_bind).await?;
        let bind = listener.local_addr()?;
        let host_info = HostInfo {
            name: config.instance_name.clone(),
            osc_ip: config.receive_addr.ip(),
            osc_port: config.receive_addr.port(),
            osc_transport: "UDP".into(),
            extensions: BTreeMap::from([("ACCESS".into(), true)]),
        };
        Ok(Self {
            listener,
            config,
            state: HttpState { host_info, bind },
        })
    }

    /// Return the actual bound HTTP endpoint.
    pub fn local_addr(&self) -> SocketAddr {
        self.state.bind
    }

    /// Advertise HTTP metadata and the actual OSC receive port on one interface.
    pub fn advertise(&self) -> Result<MdnsAdvertisement, BridgeError> {
        let daemon = scoped_daemon(self.config.mdns_interface)?;
        let monitor = match daemon.monitor() {
            Ok(monitor) => monitor,
            Err(_) => {
                let _ = daemon.shutdown();
                return Err(BridgeError::Mdns);
            }
        };
        let mut advertisement = MdnsAdvertisement {
            daemon,
            names: Vec::new(),
            monitor,
        };
        let hostname = format!("{}.local.", self.config.instance_name);
        for (kind, address) in [
            (JSON_SERVICE, self.state.bind),
            (UDP_SERVICE, self.config.receive_addr),
        ] {
            let service = ServiceInfo::new(
                kind,
                &self.config.instance_name,
                &hostname,
                address.ip(),
                address.port(),
                None::<std::collections::HashMap<String, String>>,
            )
            .map_err(|_| BridgeError::Mdns)?;
            advertisement.names.push(service.get_fullname().to_owned());
            advertisement
                .daemon
                .register(service)
                .map_err(|_| BridgeError::Mdns)?;
        }
        Ok(advertisement)
    }

    /// Serve until the caller's shutdown future resolves.
    pub async fn serve(
        self,
        shutdown: impl Future<Output = ()> + Send + 'static,
    ) -> Result<(), BridgeError> {
        let router = Router::new()
            .route("/", get(query))
            .route("/{*path}", get(query))
            .with_state(self.state);
        axum::serve(self.listener, router)
            .with_graceful_shutdown(shutdown)
            .await?;
        Ok(())
    }
}

fn scoped_daemon(interface: IpAddr) -> Result<ServiceDaemon, BridgeError> {
    if !local_ip(interface) {
        return Err(BridgeError::AddressRejected);
    }
    let daemon = ServiceDaemon::new().map_err(|_| BridgeError::Mdns)?;
    if daemon.disable_interface(IfKind::All).is_err()
        || daemon.enable_interface(IfKind::Addr(interface)).is_err()
    {
        let _ = daemon.shutdown();
        return Err(BridgeError::Mdns);
    }
    Ok(daemon)
}

/// RAII advertisements; call `check_health` to surface asynchronous multicast failures.
pub struct MdnsAdvertisement {
    daemon: ServiceDaemon,
    names: Vec<String>,
    monitor: Receiver<DaemonEvent>,
}

impl MdnsAdvertisement {
    /// Report background daemon failures without exposing service payloads.
    pub fn check_health(&self) -> Result<(), BridgeError> {
        check_monitor(&self.monitor)
    }
}

impl Drop for MdnsAdvertisement {
    fn drop(&mut self) {
        for name in &self.names {
            let _ = self.daemon.unregister(name);
        }
        let _ = self.daemon.shutdown();
    }
}

fn check_monitor(monitor: &Receiver<DaemonEvent>) -> Result<(), BridgeError> {
    for _ in 0..100 {
        match monitor.try_recv() {
            Ok(DaemonEvent::Error(_)) => return Err(BridgeError::Mdns),
            Ok(_) => {}
            Err(mdns_sd::TryRecvError::Empty) => return Ok(()),
            Err(_) => return Err(BridgeError::Mdns),
        }
    }
    Ok(())
}

fn decode_http(bytes: &[u8]) -> Result<Vec<u8>, BridgeError> {
    if bytes.len() > MAX_RESPONSE {
        return Err(BridgeError::InvalidHttp);
    }
    let split = bytes
        .windows(4)
        .position(|v| v == b"\r\n\r\n")
        .ok_or(BridgeError::InvalidHttp)?;
    if split > 8192 {
        return Err(BridgeError::InvalidHttp);
    }
    let header = std::str::from_utf8(&bytes[..split]).map_err(|_| BridgeError::InvalidHttp)?;
    let mut lines = header.split("\r\n");
    let mut status = lines
        .next()
        .ok_or(BridgeError::InvalidHttp)?
        .split_whitespace();
    if !matches!(status.next(), Some("HTTP/1.1" | "HTTP/1.0")) || status.next() != Some("200") {
        return Err(BridgeError::InvalidHttp);
    }
    let mut length = None;
    let mut chunked = false;
    for line in lines {
        let (key, value) = line.split_once(':').ok_or(BridgeError::InvalidHttp)?;
        if key.eq_ignore_ascii_case("content-length") {
            if length.is_some() {
                return Err(BridgeError::InvalidHttp);
            }
            length = Some(
                value
                    .trim()
                    .parse::<usize>()
                    .map_err(|_| BridgeError::InvalidHttp)?,
            );
        } else if key.eq_ignore_ascii_case("transfer-encoding") {
            if chunked || !value.trim().eq_ignore_ascii_case("chunked") {
                return Err(BridgeError::InvalidHttp);
            }
            chunked = true;
        }
    }
    let mut body = &bytes[split + 4..];
    if chunked {
        if length.is_some() {
            return Err(BridgeError::InvalidHttp);
        }
        let mut decoded = Vec::new();
        loop {
            let line_end = body
                .windows(2)
                .position(|v| v == b"\r\n")
                .ok_or(BridgeError::InvalidHttp)?;
            let hex =
                std::str::from_utf8(&body[..line_end]).map_err(|_| BridgeError::InvalidHttp)?;
            let len =
                usize::from_str_radix(hex.split(';').next().ok_or(BridgeError::InvalidHttp)?, 16)
                    .map_err(|_| BridgeError::InvalidHttp)?;
            body = &body[line_end + 2..];
            if len == 0 {
                // This minimal client accepts no trailers; normal OSCQuery JSON needs none.
                if body != b"\r\n" {
                    return Err(BridgeError::InvalidHttp);
                }
                return Ok(decoded);
            }
            if len > MAX_RESPONSE
                || decoded.len() + len > MAX_RESPONSE
                || body.get(len..len + 2) != Some(b"\r\n")
            {
                return Err(BridgeError::InvalidHttp);
            }
            decoded.extend_from_slice(&body[..len]);
            body = &body[len + 2..];
        }
    }
    if length.is_some_and(|length| length != body.len()) {
        return Err(BridgeError::InvalidHttp);
    }
    Ok(body.to_vec())
}

/// Fetch HOST_INFO with a bounded HTTP/1.1 GET, no DNS, proxy, redirect, or fallback.
/// `bind_ip` selects the exact outbound interface (loopback in PCVR).
pub async fn fetch_host_info(
    endpoint: SocketAddr,
    bind_ip: IpAddr,
    policy: &AddressPolicy,
) -> Result<HostInfo, BridgeError> {
    if !policy.permits(endpoint)
        || !local_ip(bind_ip)
        || bind_ip.is_ipv4() != endpoint.is_ipv4()
        || (bind_ip.is_loopback() && !endpoint.ip().is_loopback())
    {
        return Err(BridgeError::AddressRejected);
    }
    timeout(Duration::from_secs(3), async {
        let socket = if endpoint.is_ipv4() { TcpSocket::new_v4()? } else { TcpSocket::new_v6()? };
        socket.bind(SocketAddr::new(bind_ip, 0))?;
        let mut stream = socket.connect(endpoint).await?;
        let request = format!("GET /?HOST_INFO HTTP/1.1\r\nHost: {endpoint}\r\nAccept: application/json\r\nConnection: close\r\n\r\n");
        stream.write_all(request.as_bytes()).await?;
        let mut bytes = Vec::new();
        stream.take((MAX_RESPONSE + 1) as u64).read_to_end(&mut bytes).await?;
        let body = decode_http(&bytes)?;
        parse_host_info(&body, policy)
    }).await.map_err(|_| BridgeError::Timeout)?
}

/// VRChat discovery on one interface. mDNS names are hints, never authentication.
pub struct OscQueryDiscovery {
    daemon: ServiceDaemon,
    json_events: Receiver<ServiceEvent>,
    udp_events: Receiver<ServiceEvent>,
    monitor: Receiver<DaemonEvent>,
    state: DiscoveryState,
}

struct DiscoveryState {
    interface: IpAddr,
    policy: AddressPolicy,
    target: OscTarget,
    candidates: BTreeMap<String, SocketAddr>,
    selected: Option<String>,
    name_prefix: String,
    next_refresh: Instant,
}

impl OscQueryDiscovery {
    /// Browse both services with an explicit interface and destination policy.
    /// `name_prefix` defaults to `VRChat`; customize it for the client's advertised NAME.
    pub fn start(
        interface: IpAddr,
        policy: AddressPolicy,
        target: OscTarget,
        name_prefix: Option<String>,
    ) -> Result<Self, BridgeError> {
        let name_prefix = name_prefix.unwrap_or_else(|| "VRChat".into());
        if name_prefix.is_empty() || name_prefix.len() > 128 {
            return Err(BridgeError::Configuration);
        }
        target.clear()?;
        let daemon = scoped_daemon(interface)?;
        let result = (|| {
            Ok(Self {
                json_events: daemon.browse(JSON_SERVICE).map_err(|_| BridgeError::Mdns)?,
                udp_events: daemon.browse(UDP_SERVICE).map_err(|_| BridgeError::Mdns)?,
                monitor: daemon.monitor().map_err(|_| BridgeError::Mdns)?,
                daemon: daemon.clone(),
                state: DiscoveryState {
                    interface,
                    policy,
                    target,
                    candidates: BTreeMap::new(),
                    selected: None,
                    name_prefix,
                    next_refresh: Instant::now(),
                },
            })
        })();
        if result.is_err() {
            let _ = daemon.shutdown();
        }
        result
    }

    /// Process discovery or periodically revalidate HOST_INFO; propagate failures to the caller.
    /// Keep calling after transient errors: the destination remains cleared until a successful refresh.
    pub async fn step(&mut self) -> Result<(), BridgeError> {
        if check_monitor(&self.monitor).is_err() {
            self.state.target.clear()?;
            return Err(BridgeError::Mdns);
        }
        tokio::select! {
            event = self.json_events.recv_async() => {
                self.state.apply_event(self.receive_event(event)?, true)?;
            }
            event = self.udp_events.recv_async() => {
                self.state.apply_event(self.receive_event(event)?, false)?;
            }
            _ = tokio::time::sleep_until(self.state.next_refresh) => {}
        }
        if Instant::now() >= self.state.next_refresh {
            self.state.next_refresh = Instant::now() + REFRESH;
            self.state.refresh().await?;
        }
        Ok(())
    }

    fn receive_event(
        &self,
        event: Result<ServiceEvent, mdns_sd::RecvError>,
    ) -> Result<ServiceEvent, BridgeError> {
        event.map_err(|_| {
            let _ = self.state.target.clear();
            BridgeError::Mdns
        })
    }
}

impl DiscoveryState {
    fn apply_event(&mut self, event: ServiceEvent, json_service: bool) -> Result<(), BridgeError> {
        match event {
            ServiceEvent::ServiceResolved(service) => {
                let name = instance_name(
                    &service.fullname,
                    if json_service {
                        JSON_SERVICE
                    } else {
                        UDP_SERVICE
                    },
                );
                if json_service {
                    let address = select_endpoint(&service, self.interface, &self.policy);
                    if self.selected.as_ref() == Some(&name) {
                        self.target.clear()?;
                    }
                    if let Some(address) = address {
                        if self.candidates.contains_key(&name) || self.candidates.len() < 32 {
                            self.candidates.insert(name, address);
                            self.next_refresh = Instant::now();
                        }
                    } else {
                        self.candidates.remove(&name);
                    }
                } else if self.selected.as_ref() == Some(&name) {
                    // UDP advertisements trigger HOST_INFO refresh; never trust their port alone.
                    self.target.clear()?;
                    self.next_refresh = Instant::now();
                }
            }
            ServiceEvent::ServiceRemoved(_, fullname) => {
                let name = instance_name(
                    &fullname,
                    if json_service {
                        JSON_SERVICE
                    } else {
                        UDP_SERVICE
                    },
                );
                if json_service {
                    self.candidates.remove(&name);
                }
                if self.selected.as_ref() == Some(&name) {
                    self.target.clear()?;
                    self.selected = None;
                    // Drop the matching HTTP candidate on UDP loss too; wait for rediscovery.
                    self.candidates.remove(&name);
                    self.next_refresh = Instant::now();
                }
            }
            ServiceEvent::SearchStopped(_) => {
                self.target.clear()?;
                return Err(BridgeError::Mdns);
            }
            _ => {}
        }
        Ok(())
    }

    async fn refresh(&mut self) -> Result<(), BridgeError> {
        // Invalidate first so a restarted client never retains its previous port during HTTP I/O.
        self.target.clear()?;
        let candidates: Vec<_> = if let Some(selected) = &self.selected {
            self.candidates
                .get(selected)
                .map(|address| vec![(selected.clone(), *address)])
                .unwrap_or_default()
        } else {
            self.candidates
                .iter()
                .map(|(name, address)| (name.clone(), *address))
                .collect()
        };
        let mut last_error = None;
        for (name, endpoint) in candidates {
            match fetch_host_info(endpoint, self.interface, &self.policy).await {
                Ok(info) if info.name.starts_with(&self.name_prefix) => {
                    self.target
                        .update(info.target(&self.policy)?, &self.policy, LEASE)?;
                    self.selected = Some(name);
                    self.next_refresh = Instant::now() + REFRESH;
                    return Ok(());
                }
                Ok(_) => {
                    self.candidates.remove(&name);
                }
                Err(error) => {
                    last_error = Some(error);
                }
            }
        }
        self.selected = None;
        Err(last_error.unwrap_or(BridgeError::NoTarget))
    }
}

fn instance_name(fullname: &str, kind: &str) -> String {
    fullname
        .strip_suffix(kind)
        .unwrap_or(fullname)
        .trim_end_matches('.')
        .to_owned()
}

fn select_endpoint(
    service: &ResolvedService,
    interface: IpAddr,
    policy: &AddressPolicy,
) -> Option<SocketAddr> {
    service
        .addresses
        .iter()
        .map(|ip| SocketAddr::new(ip.to_ip_addr(), service.port))
        .filter(|address| {
            policy.permits(*address)
                && address.is_ipv4() == interface.is_ipv4()
                && (!interface.is_loopback() || address.ip().is_loopback())
        })
        .min()
}

impl Drop for OscQueryDiscovery {
    fn drop(&mut self) {
        let _ = self.state.target.clear();
        let _ = self.daemon.stop_browse(JSON_SERVICE);
        let _ = self.daemon.stop_browse(UDP_SERVICE);
        let _ = self.daemon.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{
        Arc,
        atomic::{AtomicU16, Ordering},
    };

    fn discovery_state() -> DiscoveryState {
        DiscoveryState {
            interface: Ipv4Addr::LOCALHOST.into(),
            policy: AddressPolicy::loopback(),
            target: OscTarget::new(),
            candidates: BTreeMap::new(),
            selected: None,
            name_prefix: "VRChat".into(),
            next_refresh: Instant::now(),
        }
    }

    fn resolved(kind: &str, port: u16) -> ServiceEvent {
        ServiceEvent::ServiceResolved(Box::new(
            ServiceInfo::new(
                kind,
                "example",
                "example.local.",
                IpAddr::V4(Ipv4Addr::LOCALHOST),
                port,
                None::<std::collections::HashMap<String, String>>,
            )
            .expect("service info")
            .as_resolved_service(),
        ))
    }

    #[test]
    fn http_framing_checks_lengths_status_and_chunks() {
        assert_eq!(
            decode_http(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}").expect("length"),
            b"{}"
        );
        assert_eq!(decode_http(b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n1\r\n{\r\n1\r\n}\r\n0\r\n\r\n").expect("chunks"), b"{}");
        for bad in [
            b"HTTP/1.1 302 Found\r\n\r\n{}".as_slice(),
            b"HTTP/1.1 200 OK\r\nContent-Length: 3\r\n\r\n{}",
            b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\nContent-Length: 2\r\n\r\n{}",
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nContent-Length: 2\r\n\r\n{}",
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: gzip\r\n\r\n{}",
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nffffffffff\r\n{}",
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n2\r\n{}\r\n0\r\n",
        ] {
            assert!(decode_http(bad).is_err());
        }
        assert!(decode_http(&vec![b'a'; MAX_RESPONSE + 1]).is_err());
    }

    #[tokio::test]
    async fn rediscovery_drops_old_ports_on_change_removal_and_http_failure() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("listener");
        let http = listener.local_addr().expect("HTTP address");
        let port = Arc::new(AtomicU16::new(12001));
        let response_port = port.clone();
        let server = tokio::spawn(async move {
            loop {
                let (mut stream, _) = listener.accept().await.expect("accept");
                let mut request = Vec::new();
                loop {
                    let mut buffer = [0; 1024];
                    let len = stream.read(&mut buffer).await.expect("read");
                    if len == 0 {
                        break;
                    }
                    request.extend_from_slice(&buffer[..len]);
                    if request.windows(4).any(|v| v == b"\r\n\r\n") {
                        break;
                    }
                    assert!(request.len() < 4096);
                }
                assert!(request.starts_with(b"GET /?HOST_INFO HTTP/1.1\r\n"));
                let body = json!({"NAME":"VRChat-test", "OSC_IP":"127.0.0.1", "OSC_PORT":response_port.load(Ordering::Relaxed), "OSC_TRANSPORT":"UDP"}).to_string();
                let response = format!(
                    "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                );
                stream.write_all(response.as_bytes()).await.expect("write");
            }
        });
        let mut state = discovery_state();
        state
            .apply_event(resolved(JSON_SERVICE, http.port()), true)
            .expect("resolved");
        state.refresh().await.expect("discover");
        assert_eq!(
            state
                .target
                .current()
                .expect("target")
                .expect("present")
                .port(),
            12001
        );
        port.store(12002, Ordering::Relaxed);
        state
            .apply_event(resolved(UDP_SERVICE, 12002), false)
            .expect("UDP change");
        assert!(state.target.current().expect("target").is_none());
        state.refresh().await.expect("refresh");
        assert_eq!(
            state
                .target
                .current()
                .expect("target")
                .expect("present")
                .port(),
            12002
        );
        // Periodic HOST_INFO polling notices a port change even without an mDNS event.
        port.store(12003, Ordering::Relaxed);
        state.refresh().await.expect("periodic refresh");
        assert_eq!(
            state
                .target
                .current()
                .expect("target")
                .expect("present")
                .port(),
            12003
        );
        state
            .apply_event(
                ServiceEvent::ServiceRemoved(
                    JSON_SERVICE.into(),
                    format!("example.{JSON_SERVICE}"),
                ),
                true,
            )
            .expect("removed");
        assert!(state.target.current().expect("target").is_none());
        assert!(state.candidates.is_empty());
        state
            .apply_event(resolved(JSON_SERVICE, http.port()), true)
            .expect("rediscovered");
        state.refresh().await.expect("discover again");
        server.abort();
        let _ = server.await;
        assert!(state.refresh().await.is_err());
        assert!(state.target.current().expect("target").is_none());
    }

    #[test]
    fn candidates_reject_unapproved_ips_and_are_bounded() {
        let mut state = discovery_state();
        for i in 0..40 {
            let service = ServiceInfo::new(
                JSON_SERVICE,
                &format!("example-{i}"),
                "example.local.",
                IpAddr::V4(Ipv4Addr::LOCALHOST),
                12345,
                None::<std::collections::HashMap<String, String>>,
            )
            .expect("service");
            state
                .apply_event(
                    ServiceEvent::ServiceResolved(Box::new(service.as_resolved_service())),
                    true,
                )
                .expect("event");
        }
        assert_eq!(state.candidates.len(), 32);
        let service = ServiceInfo::new(
            JSON_SERVICE,
            "external",
            "example.local.",
            IpAddr::V4(Ipv4Addr::new(192, 0, 2, 1)),
            12345,
            None::<std::collections::HashMap<String, String>>,
        )
        .expect("service");
        state
            .apply_event(
                ServiceEvent::ServiceResolved(Box::new(service.as_resolved_service())),
                true,
            )
            .expect("event");
        assert!(!state.candidates.contains_key("external"));
    }

    #[tokio::test]
    #[ignore = "requires multicast access and platform mDNS support"]
    async fn mdns_advertises_both_actual_ports() {
        let receive = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("receive");
        let service = OscQueryService::bind(ServiceConfig::loopback(
            receive.local_addr().expect("address"),
        ))
        .await
        .expect("service");
        let advertisement = service.advertise().expect("advertise");
        let browser = scoped_daemon(Ipv4Addr::LOCALHOST.into()).expect("browser");
        for (kind, port) in [
            (JSON_SERVICE, service.local_addr().port()),
            (UDP_SERVICE, receive.local_addr().expect("address").port()),
        ] {
            let events = browser.browse(kind).expect("browse");
            timeout(Duration::from_secs(5), async {
                loop {
                    if let ServiceEvent::ServiceResolved(info) =
                        events.recv_async().await.expect("event")
                        && info.fullname.starts_with("tc-mocap.")
                    {
                        assert_eq!(info.port, port);
                        break;
                    }
                }
            })
            .await
            .expect("discovery timeout");
        }
        advertisement.check_health().expect("health");
        browser.shutdown().expect("shutdown");
    }
}
