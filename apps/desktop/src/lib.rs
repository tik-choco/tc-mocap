//! Local-only desktop integration with bounded, independent processing workers.
mod admin;
mod admin_link;
mod avatar;
pub mod config;
mod demo;
mod device_tx;
mod download;
mod engine;
mod ingest;
mod link;
mod steamvr;
mod usb;
mod vmc;
use axum::{
    Json,
    http::StatusCode,
    response::{IntoResponse, Response},
};
pub use config::{Config, OscMode, VrSource};
use mocap_core::{VrDevice, VrPoseSource};
use mocap_local_server::{LocalServer, ServerConfig, ServerHandle};
use mocap_transport::TransportAdapter;
use mocap_vrchat_bridge::{
    AddressPolicy, OscTarget,
    osc_in::OscPoseReceiver,
    osc_out::{OscTrackerSink, OutputConfig},
    oscquery::{MdnsAdvertisement, OscQueryDiscovery, OscQueryService, ServiceConfig},
};
use serde_json::json;
use std::{
    net::{IpAddr, Ipv4Addr, SocketAddr},
    sync::{
        Arc, RwLock,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};
use tokio::task::JoinHandle;

/// Payload-free integration errors, suitable for normal logs.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("configuration: {0}")]
    Config(&'static str),
    #[error("{0}")]
    Invalid(&'static str),
    #[error("local storage I/O failed")]
    Io(#[from] std::io::Error),
    #[error("invalid configuration JSON")]
    Json(#[from] serde_json::Error),
    #[error("local listener failed")]
    Server(#[from] mocap_local_server::Error),
    #[error("OSC bridge failed")]
    Bridge(#[from] mocap_vrchat_bridge::BridgeError),
    #[error("worker queue is busy")]
    Busy,
    #[error("worker stopped")]
    Stopped,
    #[error("request origin rejected")]
    Forbidden,
}
/// Application operation result.
pub type Result<T> = std::result::Result<T, Error>;
impl IntoResponse for Error {
    fn into_response(self) -> Response {
        let (status, code, message): (StatusCode, &str, String) = match self {
            Self::Config(_) => (
                StatusCode::BAD_REQUEST,
                "invalid_input",
                "設定内容が不正です".into(),
            ),
            Self::Invalid(message) => (
                StatusCode::BAD_REQUEST,
                "invalid_input",
                if message.is_ascii() {
                    "入力内容が不正です".into()
                } else {
                    message.into()
                },
            ),
            Self::Busy => (
                StatusCode::SERVICE_UNAVAILABLE,
                "busy",
                "処理が混雑しています".into(),
            ),
            Self::Forbidden => (
                StatusCode::FORBIDDEN,
                "origin_rejected",
                "同一オリジンから操作してください".into(),
            ),
            _ => (
                StatusCode::INTERNAL_SERVER_ERROR,
                "operation_failed",
                "ローカル処理に失敗しました".into(),
            ),
        };
        (status, Json(json!({"error":code,"message":message}))).into_response()
    }
}

/// Format the Admin URL and include setup instructions when opening it manually.
pub fn admin_startup_message(url: &str, open: bool) -> String {
    let mut message = format!("Admin: {url}");
    if !open {
        message.push_str(
            "\nOpen the Admin URL in your browser. In demo mode, select Start motion preview.",
        );
    }
    message
}

/// Running local listeners and dedicated workers; explicit stop joins owned threads.
pub struct Desktop {
    server: Option<ServerHandle>,
    transport: Arc<RwLock<Option<Arc<mocap_transport_mistlib::LinkedTransport>>>>,
    /// Actual loopback administration endpoint.
    pub admin_addr: SocketAddr,
    control: engine::Control,
    usb: usb::Usb,
    downloads: download::Downloads,
    fusion: Option<std::thread::JoinHandle<()>>,
    demo_input: Option<std::thread::JoinHandle<()>>,
    tasks: Vec<JoinHandle<()>>,
    advertisement: Option<Arc<MdnsAdvertisement>>,
    /// Actual OSC receive endpoint; port zero means input is disabled in demo mode.
    pub osc_receive_addr: SocketAddr,
}
impl Desktop {
    /// Start only explicit, validated interfaces; no external communication fallback.
    pub async fn start(config: Config) -> Result<Self> {
        Self::start_inner(config, None).await
    }
    async fn start_inner(
        config: Config,
        injected: Option<Arc<mocap_transport_mistlib::LinkedTransport>>,
    ) -> Result<Self> {
        Self::start_with_steamvr(config, injected, steamvr::Package::new).await
    }
    async fn start_with_steamvr(
        mut config: Config,
        injected: Option<Arc<mocap_transport_mistlib::LinkedTransport>>,
        package: impl FnOnce(&Config) -> Arc<steamvr::Package>,
    ) -> Result<Self> {
        if config.demo {
            config.data_dir = config.data_dir.join("demo");
            config.auto_download_models = false;
            config.camera_configurations.clear();
            config.osc_mode = OscMode::Pcvr;
            config.manual_target = None;
        }
        config.validate()?;
        let offline = injected.is_some() || config.demo;
        let target = OscTarget::new();
        let (bind_ip, policy) = match config.osc_mode {
            OscMode::Pcvr => (IpAddr::V4(Ipv4Addr::LOCALHOST), AddressPolicy::loopback()),
            OscMode::Standalone { approved_address } => (
                route_local_ip(approved_address)?,
                AddressPolicy::approved_lan(vec![approved_address.ip()])?,
            ),
        };
        if let Some(manual) = config.manual_target {
            target.update(manual, &policy, Duration::from_secs(5))?;
        }
        let receiver = if config.demo {
            None
        } else {
            Some(Arc::new(match config.osc_mode {
                OscMode::Pcvr => OscPoseReceiver::bind_loopback(config.osc_receive_port).await?,
                OscMode::Standalone { approved_address } => {
                    OscPoseReceiver::bind_approved(
                        SocketAddr::new(bind_ip, config.osc_receive_port),
                        approved_address,
                    )
                    .await?
                }
            }))
        };
        let osc_receive_addr = receiver
            .as_ref()
            .map(|r| r.local_addr())
            .transpose()?
            .unwrap_or(SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 0));
        let sink_config = OutputConfig {
            // The dedicated tick limits output; allow for scheduler jitter here.
            rate_hz: config.output_rate_hz * 2,
            ..Default::default()
        };
        let sink = match config.osc_mode {
            OscMode::Pcvr => OscTrackerSink::bind_pcvr(
                config.manual_target.is_some_and(|a| a.is_ipv6()),
                target.clone(),
                sink_config,
            )?,
            OscMode::Standalone { approved_address } => OscTrackerSink::bind_approved(
                SocketAddr::new(bind_ip, 0),
                approved_address,
                target.clone(),
                sink_config,
            )?,
        };
        let service = if config.demo {
            None
        } else {
            Some(
                OscQueryService::bind(ServiceConfig {
                    http_bind: SocketAddr::new(bind_ip, config.oscquery_port),
                    receive_addr: osc_receive_addr,
                    mdns_interface: bind_ip,
                    instance_name: "tc-mocap".into(),
                })
                .await?,
            )
        };
        let advertised = Arc::new(AtomicBool::new(false));
        let discovered = Arc::new(AtomicBool::new(false));
        // Network harnesses deliberately avoid multicast sockets.
        let advertisement = if offline {
            None
        } else {
            match service
                .as_ref()
                .expect("OSCQuery service in normal mode")
                .advertise()
            {
                Ok(a) => {
                    advertised.store(true, Ordering::Release);
                    Some(a)
                }
                Err(_) => {
                    tracing::warn!("OSCQuery advertisement unavailable");
                    None
                }
            }
        };
        let advertisement = advertisement.map(Arc::new);
        let mut discovery = if config.manual_target.is_some() || offline {
            None
        } else {
            match OscQueryDiscovery::start(bind_ip, policy.clone(), target.clone(), None) {
                Ok(discovery) => Some(discovery),
                Err(_) => {
                    tracing::warn!("OSC target discovery unavailable");
                    None
                }
            }
        };
        let steamvr_link = steamvr::Link::bind(&config);
        let steamvr_package = package(&config);
        let initial_package = steamvr_package.clone();
        tokio::task::spawn_blocking(move || initial_package.refresh())
            .await
            .map_err(|_| Error::Stopped)?;
        let steamvr_output =
            steamvr::Output::new(steamvr_link.clone(), steamvr_package.clone(), &config);
        let (control, fusion) =
            engine::start(config.clone(), sink, target.clone(), steamvr_output)?;
        let usb = usb::Usb::new(config.clone(), control.clone());
        let downloads = download::Downloads::new(config.clone(), control.stop.clone());
        let server_status = Arc::new(RwLock::new(json!({})));
        let peers = Arc::new(RwLock::new(json!([])));
        let admin = admin::Admin {
            config: config.clone(),
            control: control.clone(),
            usb: usb.clone(),
            downloads: downloads.clone(),
            server: server_status.clone(),
            peers: peers.clone(),
            advertised: advertised.clone(),
            discovered: discovered.clone(),
            steamvr: steamvr_package.clone(),
        };
        let transport = Arc::new(RwLock::new(injected));
        let pairing = admin_link::Pairing {
            demo: config.demo,
            transport: transport.clone(),
            pwa_url: config.pwa_url.clone(),
            server: server_status.clone(),
        };
        *server_status.write().map_err(|_| Error::Stopped)? = json!({"transport":"mistlib","signaling":"starting","room_joined":false,"pwa_url":config.pwa_url,"pairing_open":false});
        let mut server_config = ServerConfig::new(config.data_dir.clone());
        server_config.admin_port = config.admin_port;
        let mut router = admin::router(admin)
            .merge(admin_link::router(pairing.clone()))
            .merge(avatar::router(config.data_dir.clone()));
        if config.admin_ui_dir.is_none() {
            router = router.merge(embedded_admin());
        }
        server_config.extra_admin_router = Some(router);
        server_config.admin_ui_dir = config.admin_ui_dir.clone();
        let server = match LocalServer::start(server_config).await {
            Ok(server) => server,
            Err(e) => {
                control.stop.store(true, Ordering::Release);
                let _ = fusion.join();
                return Err(e.into());
            }
        };
        let admin_addr = server.admin_addr;
        let demo_input = if config.demo {
            match demo::start(control.clone(), config.demo_no_vr) {
                Ok(thread) => Some(thread),
                Err(error) => {
                    control.stop.store(true, Ordering::Release);
                    server.stop().await;
                    let _ = fusion.join();
                    return Err(error);
                }
            }
        } else {
            None
        };
        if !offline
            && config.auto_download_models
            && ((config.ort_dylib.is_none() && config.model_manifest.is_none())
                || usb::usb_inference_status(&config) != "ready")
        {
            let _ = downloads.start();
        }
        let mut tasks = Vec::new();
        let input = control.clone();
        let demo = config.demo;
        tasks.push(tokio::spawn(async move {
            steamvr_link.receive(input, demo).await;
        }));
        tasks.push(tokio::spawn(async move {
            loop {
                tokio::time::sleep(Duration::from_secs(1)).await;
                let package = steamvr_package.clone();
                if tokio::task::spawn_blocking(move || package.refresh())
                    .await
                    .is_err()
                {
                    break;
                }
            }
        }));
        let connection_slot = transport.clone();
        let connection_config = config.clone();
        let connection_control = control.clone();
        tasks.push(tokio::spawn(async move {
            if connection_config.demo {
                if let Ok(mut status) = pairing.server.write() {
                    *status = json!({"transport":"mistlib","signaling":"disabled","room_joined":false,
                        "pwa_url":connection_config.pwa_url,"pairing_open":false,"disabled_reason":"demo"});
                }
                return;
            }
            let existing = connection_slot.read().ok().and_then(|s| s.clone());
            let linked = match existing {
                Some(linked) => Some(linked),
                None => {
                    let settings = connection_config.clone();
                    let result = tokio::task::spawn_blocking(move || {
                        link::Installation::load(&settings).and_then(|i| {
                            i.native(&settings)
                                .map_err(|_| Error::Invalid("mistlib startup failed"))
                        })
                    })
                    .await;
                    match result {
                        Ok(Ok(linked)) => Some(Arc::new(linked)),
                        _ => {
                            tracing::error!("mistlib startup failed");
                            None
                        }
                    }
                }
            };
            if connection_control.stop.load(Ordering::Acquire) {
                if let Some(linked) = linked {
                    linked.shutdown();
                }
                return;
            }
            if let Ok(mut slot) = connection_slot.write() {
                *slot = linked.clone();
            }
            pairing.refresh();
            if let Some(linked) = linked {
                let (tx, events) = tokio::sync::mpsc::channel(1024);
                if linked.start(tx).is_err() {
                    linked.shutdown();
                    pairing.refresh();
                    return;
                }
                let sender = linked.clone();
                connection_control
                    .device_tx
                    .install(Box::new(move |device, body| {
                        let envelope = mocap_protocol::pb::Envelope {
                            protocol_version: 1,
                            body: Some(body),
                        };
                        mocap_protocol::encode_envelope(&envelope).is_ok_and(|bytes| {
                            sender
                                .send(
                                    mocap_transport::PeerHandle(device.0),
                                    mocap_transport::Delivery::Reliable,
                                    bytes.into(),
                                )
                                .is_ok()
                        })
                    }));
                let refresh = pairing.clone();
                let status_control = connection_control.clone();
                let ingest = ingest::run(
                    connection_config,
                    linked.clone(),
                    events,
                    connection_control,
                    peers,
                );
                tokio::pin!(ingest);
                let mut timer = tokio::time::interval(Duration::from_millis(250));
                loop {
                    tokio::select! {
                        _ = &mut ingest => break,
                        _ = timer.tick() => {
                            refresh.refresh();
                            if status_control.stop.load(Ordering::Acquire) {
                                break;
                            }
                        }
                    }
                }
                linked.shutdown();
                refresh.refresh();
            }
        }));
        let input = control.clone();
        if let Some(vr) = receiver {
            tasks.push(tokio::spawn(async move {
                loop {
                    if input.stop.load(Ordering::Acquire) {
                        break;
                    }
                    match tokio::time::timeout(Duration::from_millis(100), vr.receive_once()).await
                    {
                        Ok(Ok(_)) => {
                            for device in
                                [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist]
                            {
                                if let Some(sample) = vr.latest(device) {
                                    let _ = input.input.try_send(engine::Input::Vr(
                                        Some(VrSource::VrchatOsc),
                                        sample,
                                    ));
                                }
                            }
                        }
                        Ok(Err(_)) => tracing::warn!("VR pose input rejected"),
                        Err(_) => {}
                    }
                }
            }));
        }
        let stop = control.stop.clone();
        let service_status = advertised.clone();
        if let Some(service) = service {
            tasks.push(tokio::spawn(async move {
                let result = service
                    .serve(async move {
                        while !stop.load(Ordering::Acquire) {
                            tokio::time::sleep(Duration::from_millis(50)).await;
                        }
                    })
                    .await;
                service_status.store(false, Ordering::Release);
                if result.is_err() {
                    tracing::error!("OSCQuery listener failed");
                }
            }));
        }
        if let Some(advertisement) = advertisement.clone() {
            let stop = control.stop.clone();
            let status = advertised.clone();
            tasks.push(tokio::spawn(async move {
                while !stop.load(Ordering::Acquire) {
                    if advertisement.check_health().is_err() {
                        status.store(false, Ordering::Release);
                        tracing::error!("OSCQuery advertisement failed");
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(250)).await;
                }
            }));
        }
        let manual = config.manual_target;
        let stop = control.stop.clone();
        let discovery_status = discovered;
        tasks.push(tokio::spawn(async move {
            loop {
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if let Some(manual) = manual {
                    let _ = target.update(manual, &policy, Duration::from_secs(5));
                    tokio::time::sleep(Duration::from_secs(1)).await;
                } else if let Some(discovery) = discovery.as_mut() {
                    match tokio::time::timeout(Duration::from_millis(100), discovery.step()).await {
                        Ok(Err(_)) => {
                            discovery_status.store(false, Ordering::Release);
                            tracing::warn!("OSC target discovery failed");
                            tokio::time::sleep(Duration::from_millis(100)).await;
                        }
                        _ => discovery_status
                            .store(target.current().ok().flatten().is_some(), Ordering::Release),
                    }
                } else {
                    tokio::time::sleep(Duration::from_millis(100)).await;
                }
            }
        }));
        // Restore profiles, but never restore session readiness or VR alignment.
        let dir = config.data_dir.join("calibration");
        let loader = control.clone();
        let intrinsic_dir = config.data_dir.join("intrinsics");
        tasks.push(tokio::spawn(async move {
            if config.demo {
                return;
            }
            let intrinsics = tokio::task::spawn_blocking(move || {
                std::fs::read_dir(intrinsic_dir)
                    .into_iter()
                    .flatten()
                    .flatten()
                    .take(32)
                    .filter_map(|e| {
                        std::fs::read(e.path()).ok().and_then(|b| {
                            serde_json::from_slice::<engine::calib::IntrinsicProfile>(&b).ok()
                        })
                    })
                    .collect::<Vec<_>>()
            })
            .await
            .unwrap_or_default();
            for p in intrinsics {
                let _ = loader.request(engine::Action::RestoreIntrinsic(p)).await;
            }
            let profiles = tokio::task::spawn_blocking(move || {
                let mut profiles = Vec::new();
                if let Ok(entries) = std::fs::read_dir(dir) {
                    for entry in entries.flatten().take(32) {
                        if let Ok(text) = std::fs::read_to_string(entry.path())
                            && let Ok(profile) =
                                mocap_calibration::profile::CalibrationProfile::from_json(&text)
                        {
                            profiles.push(profile);
                        }
                    }
                }
                profiles
            })
            .await
            .unwrap_or_default();
            for profile in profiles {
                let _ = loader
                    .request(engine::Action::Restore(Box::new(profile)))
                    .await;
            }
        }));
        let mut failures = server.subscribe();
        let output = control.output.clone();
        tasks.push(tokio::spawn(async move {
            while let Ok(event) = failures.recv().await {
                if matches!(event, mocap_local_server::AdminEvent::ListenerFailed { .. }) {
                    output.store(false, Ordering::Release);
                    tracing::error!("local listener failed; output stopped");
                }
            }
        }));
        Ok(Self {
            server: Some(server),
            transport,
            admin_addr,
            control,
            usb,
            downloads,
            fusion: Some(fusion),
            demo_input,
            tasks,
            advertisement,
            osc_receive_addr,
        })
    }
    /// Count completed fusion ticks without exposing poses or timing secrets.
    pub fn fusion_ticks(&self) -> u64 {
        self.control.ticks.load(Ordering::Relaxed)
    }
    /// Stop sends immediately, then release I/O and blocking workers independently.
    pub async fn stop(mut self) {
        self.control.output.store(false, Ordering::Release);
        self.control.stop.store(true, Ordering::Release);
        if let Some(thread) = self.demo_input.take() {
            let _ = tokio::task::spawn_blocking(move || thread.join()).await;
        }
        self.usb.shutdown().await;
        self.downloads.shutdown().await;
        if let Ok(slot) = self.transport.read()
            && let Some(transport) = slot.as_ref()
        {
            transport.shutdown();
        }
        for task in &self.tasks {
            task.abort();
        }
        for task in self.tasks.drain(..) {
            let _ = task.await;
        }
        if let Some(server) = self.server.take() {
            server.stop().await;
        }
        self.advertisement.take();
        if let Some(thread) = self.fusion.take() {
            let _ = tokio::task::spawn_blocking(move || thread.join()).await;
        }
    }
}
impl Drop for Desktop {
    fn drop(&mut self) {
        self.control.output.store(false, Ordering::Release);
        self.control.stop.store(true, Ordering::Release);
        self.usb.stop_all();
        if let Ok(slot) = self.transport.read()
            && let Some(transport) = slot.as_ref()
        {
            transport.shutdown();
        }
        for task in &self.tasks {
            task.abort();
        }
    }
}

#[cfg(test)]
mod tests;

fn route_local_ip(destination: SocketAddr) -> Result<IpAddr> {
    let bind = if destination.is_ipv4() {
        "0.0.0.0:0"
    } else {
        "[::]:0"
    };
    let socket = std::net::UdpSocket::bind(bind)?;
    socket.connect(destination)?;
    let ip = socket.local_addr()?.ip();
    if ip.is_unspecified() {
        return Err(Error::Config("OSC route unavailable"));
    }
    Ok(ip)
}

/// Built-in administration assets make startup independent of the working directory.
fn embedded_admin() -> axum::Router {
    use axum::{Router, http::header, routing::get};
    Router::new()
        .route(
            "/",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/html; charset=utf-8")],
                    include_str!("../ui/index.html"),
                )
            }),
        )
        .route(
            "/index.html",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/html; charset=utf-8")],
                    include_str!("../ui/index.html"),
                )
            }),
        )
        .route(
            "/app.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/app.js"),
                )
            }),
        )
        .route(
            "/copy.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/copy.js"),
                )
            }),
        )
        .route(
            "/format.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/format.js"),
                )
            }),
        )
        .route(
            "/preview.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/preview.js"),
                )
            }),
        )
        .route(
            "/view3d.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/view3d.js"),
                )
            }),
        )
        .route(
            "/vendor/vrm-runtime.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/vendor/vrm-runtime.js"),
                )
            }),
        )
        .route(
            "/avatar.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/avatar.js"),
                )
            }),
        )
        .route(
            "/retarget.js",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
                    include_str!("../ui/retarget.js"),
                )
            }),
        )
        .route(
            "/style.css",
            get(|| async {
                (
                    [(header::CONTENT_TYPE, "text/css; charset=utf-8")],
                    include_str!("../ui/style.css"),
                )
            }),
        )
}
