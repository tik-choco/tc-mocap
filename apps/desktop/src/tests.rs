use super::*;
use mocap_calibration::{
    profile::{CalibrationProfile, CameraConfiguration, Crop, FocusCondition},
    quality::{Criterion, CriterionKind, QualityReport, ReprojectionStatistics},
    vr_alignment::RigidTransform,
};
use mocap_core::*;
use mocap_link::{Action as LinkAction, DeviceLink, Invite, PcIdentity, ResumeRecord};
use mocap_protocol::{encode_envelope, pb};
use mocap_synthetic_input::{
    motion::Motion,
    observe::Observer,
    rig::{self, Resolution, VirtualCamera},
    skeleton::Skeleton,
};
use mocap_transport_mistlib::{LinkedTransport, RawEvent, RawSend};
use mocap_vrchat_bridge::coords;
use rosc::{OscMessage, OscPacket, OscType};
use std::{
    collections::BTreeMap,
    io::{Read, Write},
    net::{TcpStream, UdpSocket},
    path::PathBuf,
    time::Instant,
};

#[test]
fn admin_startup_message_guides_manual_browser_opening() {
    let url = "http://127.0.0.1:8080/";
    let message = admin_startup_message(url, false);
    assert!(message.contains(url));
    assert!(message.contains("Open the Admin URL in your browser"));
    assert!(message.contains("Start motion preview"));
}
use tokio::sync::mpsc;

pub(crate) struct Directory(pub(crate) PathBuf);
impl Directory {
    pub(crate) fn new() -> Self {
        static ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let dir = std::env::temp_dir().join(format!(
            "mocap-desktop-test-{}-{}",
            std::process::id(),
            ID.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}
impl Drop for Directory {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}
/// Wait-until loops stop as soon as their condition holds, so this budget only
/// matters when every test in the crate shares a busy machine in a debug build.
const SLOW_RUN_FACTOR: u32 = 10;
fn patience(seconds: u64) -> Duration {
    Duration::from_secs(seconds) * SLOW_RUN_FACTOR
}
fn test_config(dir: &Directory) -> Config {
    let ui = dir.0.join("ui");
    std::fs::create_dir_all(&ui).unwrap();
    std::fs::write(ui.join("index.html"), "local admin UI").unwrap();
    Config {
        data_dir: dir.0.join("data"),
        // Let the OS assign the port; a probed-then-released port can be taken
        // by a parallel test before the app binds it.
        admin_port: 0,
        admin_ui_dir: Some(ui),
        auto_download_models: false,
        ..Default::default()
    }
}
fn keypair() -> Arc<PcIdentity> {
    Arc::new(PcIdentity::generate().unwrap().0)
}
fn device_id(key: &PcIdentity) -> DeviceId {
    DeviceId(mocap_link::crypto::device_id(&key.public_key()))
}
pub(crate) fn configuration(camera: &VirtualCamera) -> CameraConfiguration {
    let size = camera.model.intrinsics.size;
    CameraConfiguration {
        camera: camera.key,
        lens_id: "fixed-lens".into(),
        resolution: size,
        crop: Crop {
            x: 0,
            y: 0,
            width: size.width,
            height: size.height,
        },
        focus: FocusCondition::Locked {
            setting_id: "fixed-focus".into(),
        },
    }
}
pub(crate) fn profile(camera: &VirtualCamera) -> CalibrationProfile {
    use CriterionKind::*;
    let criteria = [
        ReprojectionMedian,
        ReprojectionP95,
        FitFrameCount,
        ValidationFrameCount,
        Coverage,
        DepthRange,
        ViewingAngleSpread,
        PositiveDepth,
        ImageBounds,
        StableCenter,
        StableRotation,
        StabilitySubsets,
        ObservationTimeSpan,
    ]
    .map(|kind| Criterion {
        kind,
        passed: true,
        measured: Some(1.0),
        limit: 1.0,
    })
    .to_vec();
    CalibrationProfile {
        method: Default::default(),
        world: Default::default(),
        vr_source: Default::default(),
        vr_anchored: None,
        body_anchored: None,
        configuration: configuration(camera),
        intrinsics: camera.model.intrinsics,
        extrinsics: camera.model.extrinsics,
        quality: QualityReport {
            passed: true,
            validation_reprojection: Some(
                ReprojectionStatistics::from_residuals(&[0.0; 32]).unwrap(),
            ),
            criteria,
        },
        created_at: "2026-01-01T00:00:00Z".into(),
    }
}
#[derive(Clone)]
struct Client {
    admin: SocketAddr,
    linked: Arc<LinkedTransport>,
}
impl Client {
    fn request(
        &self,
        method: &str,
        path: &str,
        body: serde_json::Value,
    ) -> (u16, String, serde_json::Value) {
        let addr = self.admin;
        let mut stream = TcpStream::connect(addr).unwrap();
        stream.set_read_timeout(Some(patience(2))).unwrap();
        stream.set_write_timeout(Some(patience(2))).unwrap();
        // Match the browser: GET has no body. Unread GET bytes can reset a
        // closing static-asset connection after a large response was sent.
        let bytes = if method == "GET" {
            Vec::new()
        } else {
            serde_json::to_vec(&body).unwrap()
        };
        write!(stream,"{method} {path} HTTP/1.1\r\nHost: {addr}\r\nOrigin: http://{addr}\r\nX-Mocap-Admin: 1\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",bytes.len()).unwrap();
        stream.write_all(&bytes).unwrap();
        stream.flush().unwrap();
        let mut bytes = Vec::new();
        stream.read_to_end(&mut bytes).unwrap();
        let sep = bytes.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        let headers = String::from_utf8(bytes[..sep].to_vec()).unwrap();
        let status = headers.split_whitespace().nth(1).unwrap().parse().unwrap();
        let text = String::from_utf8_lossy(&bytes[sep + 4..]).to_string();
        let body = serde_json::from_str(&text).unwrap_or_else(|_| json!({"text":text}));
        (status, headers, body)
    }
    fn admin(&self, method: &str, path: &str, body: serde_json::Value) -> serde_json::Value {
        let (status, headers, body) = self.request(method, path, body);
        assert!((200..300).contains(&status), "{path}: {status} {body}");
        assert!(
            headers
                .to_ascii_lowercase()
                .contains("cache-control: no-store")
        );
        body
    }
    fn pair(&self, device: &mut Device) {
        device
            .inbound
            .blocking_send(RawEvent::Message {
                peer_id: "unmapped-peer".into(),
                delivery: None,
                bytes: vec![1, 2, 3].into(),
            })
            .unwrap();
        let metadata = self.admin("POST", "/api/admin/pairing/open", json!(null));
        assert!(metadata.get("url").is_none());
        assert!(!metadata.to_string().contains("token"));
        assert!(metadata.get("invite_id").is_some());
        let url = self
            .linked
            .invite_url("https://example.com/", link::now())
            .unwrap();
        let invite = Invite::parse(&url, link::now()).unwrap();
        device.begin(
            DeviceLink::pair(
                device.key.clone(),
                invite,
                device.peer.clone(),
                "synthetic device".into(),
            )
            .unwrap(),
        );
        let deadline = Instant::now() + patience(2);
        while device.sas.is_none() && Instant::now() < deadline {
            device.pump(Duration::from_millis(10));
        }
        let state = self.admin("GET", "/api/admin/state", json!(null));
        assert!(!state.to_string().contains("token"));
        assert!(!state.to_string().contains("https://"));
        let pending = &state["pending"][0];
        assert_eq!(pending["sas"].as_str(), device.sas.as_deref());
        assert!(state["devices"].as_array().unwrap().is_empty());
        assert!(!device.accepted, "device accepted before approval");
        let status = self.admin("GET", "/api/admin/status", json!(null));
        assert!(
            status["privacy"]["authenticated_peers"]
                .as_array()
                .unwrap()
                .is_empty()
        );
        let pending_id = pending["pending_id"].as_str().unwrap();
        self.admin(
            "POST",
            &format!("/api/admin/pairing/{pending_id}/approve"),
            json!(null),
        );
        device.wait_accepted();
        assert_eq!(
            self.request("GET", "/api/admin/pairing/qr.svg", json!(null))
                .0,
            404
        );
    }
}
// Bounded in-memory raw endpoint: no receive delivery hint, as with mistlib.
// All application payloads still pass the real authenticated encryption link.
struct Device {
    key: Arc<PcIdentity>,
    peer: String,
    inbound: mpsc::Sender<RawEvent>,
    outbound: mpsc::Receiver<RawSend>,
    link: Option<DeviceLink>,
    resume: Option<ResumeRecord>,
    sas: Option<String>,
    accepted: bool,
    closed: bool,
    wire_session: u64,
    calibration_controls: Vec<pb::CalibrationControl>,
}
impl Device {
    fn new(config: &Config, key: Arc<PcIdentity>) -> (Arc<LinkedTransport>, Self) {
        let installation = link::Installation::load(config).unwrap();
        let (inbound, input) = mpsc::channel(128);
        let (output, outbound) = mpsc::channel(128);
        let linked = Arc::new(
            LinkedTransport::with_raw(
                installation.identity,
                installation.authority,
                installation.room,
                installation.pc_peer_id,
                installation.persist,
                input,
                output,
            )
            .unwrap(),
        );
        (
            linked,
            Self {
                key,
                peer: "synthetic-phone".into(),
                inbound,
                outbound,
                link: None,
                resume: None,
                sas: None,
                accepted: false,
                closed: false,
                wire_session: 0,
                calibration_controls: Vec::new(),
            },
        )
    }
    fn raw(&self, bytes: Vec<u8>) {
        self.inbound
            .blocking_send(RawEvent::Message {
                peer_id: self.peer.clone(),
                delivery: None,
                bytes: bytes.into(),
            })
            .unwrap();
    }
    fn actions(&mut self, actions: Vec<LinkAction>) {
        for action in actions {
            match action {
                LinkAction::Send { bytes, .. } => self.raw(bytes),
                LinkAction::PairingPending { sas, .. } => self.sas = Some(sas),
                LinkAction::Accepted { resume, .. } => {
                    self.accepted = true;
                    if resume.is_some() {
                        self.resume = resume;
                    }
                }
                LinkAction::Closed { .. } => self.closed = true,
                LinkAction::SignalingSecretRotated { resume } => {
                    self.resume = Some(resume);
                    self.accepted = false;
                    self.closed = true;
                }
                LinkAction::Deliver(bytes) => {
                    let env = mocap_protocol::decode_envelope(&bytes).unwrap();
                    match env.body {
                        Some(pb::envelope::Body::TimeSync(mut sync)) => {
                            sync.device_clock_id = 42;
                            sync.device_receive_ns = HostClock::now().0;
                            sync.device_send_ns = HostClock::now().0;
                            self.send(wire(pb::envelope::Body::TimeSync(sync))).unwrap();
                        }
                        Some(pb::envelope::Body::CalibrationControl(control)) => {
                            self.calibration_controls.push(control);
                        }
                        _ => {}
                    }
                }
            }
        }
    }
    fn begin(&mut self, mut link: DeviceLink) {
        static NEXT_SESSION: std::sync::atomic::AtomicU64 =
            std::sync::atomic::AtomicU64::new(9_007_199_254_740_993);
        let session = NEXT_SESSION.fetch_add(2, Ordering::Relaxed);
        self.wire_session = session + u64::from(session == device_id(&self.key).0);
        self.inbound
            .blocking_send(RawEvent::PeerConnected {
                peer_id: self.peer.clone(),
            })
            .unwrap();
        let actions = link.start(link::now()).unwrap();
        self.link = Some(link);
        self.accepted = false;
        self.closed = false;
        self.actions(actions);
    }
    fn pump(&mut self, duration: Duration) {
        let deadline = Instant::now() + duration;
        loop {
            match self.outbound.try_recv() {
                Ok(raw) => {
                    if raw.peer_id != self.peer {
                        continue;
                    }
                    let actions = self.link.as_mut().unwrap().handle_on(
                        match raw.delivery {
                            mocap_transport::Delivery::Reliable => mocap_link::Delivery::Reliable,
                            mocap_transport::Delivery::Unreliable => {
                                mocap_link::Delivery::Unreliable
                            }
                        },
                        &raw.bytes,
                        link::now(),
                    );
                    self.actions(actions);
                }
                Err(mpsc::error::TryRecvError::Empty) if Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(1))
                }
                Err(_) => break,
            }
            if Instant::now() >= deadline {
                break;
            }
        }
    }
    fn wait_accepted(&mut self) {
        let deadline = Instant::now() + patience(2);
        while !self.accepted && Instant::now() < deadline {
            self.pump(Duration::from_millis(10));
        }
        assert!(self.accepted, "link authentication never completed");
    }
    fn reconnect(&mut self) {
        let previous_session = self.wire_session;
        self.inbound
            .blocking_send(RawEvent::PeerDisconnected {
                peer_id: self.peer.clone(),
            })
            .unwrap();
        while self.outbound.try_recv().is_ok() {}
        // A new raw peer id separates delayed records from the old session.
        self.peer.push('r');
        let link = DeviceLink::resume(
            self.key.clone(),
            self.resume.clone().unwrap(),
            self.peer.clone(),
            "synthetic device".into(),
        )
        .unwrap();
        self.begin(link);
        assert_ne!(self.wire_session, previous_session);
        self.wait_accepted();
        hello(self);
    }
    fn send(&mut self, bytes: Vec<u8>) -> std::result::Result<(), mocap_link::Error> {
        let delivery = if mocap_protocol::decode_envelope(&bytes)
            .is_ok_and(|envelope| matches!(envelope.body, Some(pb::envelope::Body::Pose2dFrame(_))))
        {
            mocap_link::Delivery::Unreliable
        } else {
            mocap_link::Delivery::Reliable
        };
        let frame = self
            .link
            .as_mut()
            .unwrap()
            .seal(delivery, &bytes, link::now())?;
        self.raw(frame);
        Ok(())
    }
    fn wait_closed(&mut self) {
        let deadline = Instant::now() + patience(2);
        while !self.closed && Instant::now() < deadline {
            self.pump(Duration::from_millis(10));
        }
        assert!(
            self.closed,
            "invalid input did not close authenticated link"
        );
    }
}
fn wire(body: pb::envelope::Body) -> Vec<u8> {
    encode_envelope(&pb::Envelope {
        protocol_version: 1,
        body: Some(body),
    })
    .unwrap()
}
fn hello(device: &mut Device) {
    let id = device_id(&device.key).0;
    device
        .send(wire(pb::envelope::Body::Hello(pb::Hello {
            min_protocol_version: 1,
            max_protocol_version: 1,
            device_id: id,
            session_id: device.wire_session,
            mode: pb::ProcessingMode::KeypointsOnly as i32,
            app_version: "synthetic".into(),
        })))
        .unwrap();
}
fn descriptor(camera: &VirtualCamera) -> pb::CameraDescriptor {
    pb::CameraDescriptor {
        camera_index: camera.key.index,
        camera_epoch: 1,
        width: camera.model.intrinsics.size.width,
        height: camera.model.intrinsics.size.height,
        fps: 30.0,
        orientation: pb::Orientation::Orientation0 as i32,
        focus_locked: true,
        intrinsics_revision: camera.model.intrinsics.revision,
        ..Default::default()
    }
}
pub(crate) fn frame(
    camera: &VirtualCamera,
    session: u64,
    sequence: u64,
    now: HostTime,
) -> pb::Pose2DFrame {
    let truth = Motion::Stand.sample(&Skeleton::default(), now.as_secs_f64());
    let mut observer = Observer::new(42);
    let observation = observer.observe(camera, &truth, sequence).observation;
    pb::Pose2DFrame {
        details: Vec::new(),
        session_id: session,
        camera_index: camera.key.index,
        camera_epoch: 1,
        sequence,
        model_id: "synthetic-pose".into(),
        joint_schema_id: "semantic-v1".into(),
        model_revision: "1".into(),
        person_track_id: 1,
        source_clock_id: 42,
        frame_timestamp_ns: now.0,
        timestamp_kind: pb::TimestampKind::Sensor as i32,
        timestamp_uncertainty_us: 100,
        inference_end_ns: now.0,
        image_width: camera.model.intrinsics.size.width,
        image_height: camera.model.intrinsics.size.height,
        orientation: pb::Orientation::Orientation0 as i32,
        crop_to_image: Some(pb::Affine2D {
            a: 1.0,
            d: 1.0,
            ..Default::default()
        }),
        intrinsics_revision: camera.model.intrinsics.revision,
        joints: observation
            .joints
            .iter()
            .map(|j| pb::JointObservation {
                joint: j.joint as u32,
                u: j.u,
                v: j.v,
                score: j.score,
                visibility: j.visibility,
            })
            .collect(),
        blur: None,
        inference_us: 1,
        dropped_frames: 0,
    }
}
fn send_vr(addr: SocketAddr, pose: Pose3) {
    let (position, rotation) = coords::to_unity(pose);
    let packet = OscPacket::Message(OscMessage {
        addr: "/tracking/vrsystem/rightwrist/pose".into(),
        args: position
            .iter()
            .chain(rotation.iter())
            .map(|v| OscType::Float(*v as f32))
            .collect(),
    });
    UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .unwrap()
        .send_to(&rosc::encoder::encode(&packet).unwrap(), addr)
        .unwrap();
}

#[test]
fn cli_starts_without_lan_options_and_rejects_retired_flags() {
    assert!(matches!(
        config::parse_cli(Vec::<String>::new()).unwrap(),
        config::Cli::Run { .. }
    ));
    for args in [
        vec!["--lan-ip", "192.168.1.2"],
        vec!["--pwa-dist", "pwa"],
        vec!["--output-rate", "50"],
        vec!["--manual-target", "198.51.100.1:9000"],
        vec!["--allow-loopback-lan-for-tests", "true"],
    ] {
        assert!(config::parse_cli(args.into_iter().map(String::from)).is_err());
    }
    assert!(matches!(
        config::parse_cli(["--help".into()]).unwrap(),
        config::Cli::Help
    ));
    assert!(matches!(
        config::parse_cli(["--print-config".into()]).unwrap(),
        config::Cli::Run {
            print_config: true,
            ..
        }
    ));
}

#[test]
fn installation_restores_identity_and_routing() {
    let dir = Directory::new();
    let config = test_config(&dir);
    let first = link::Installation::load(&config).unwrap();
    let restored = link::Installation::load(&config).unwrap();
    assert_eq!(first.identity.public_key(), restored.identity.public_key());
    assert_eq!(first.room, restored.room);
    assert_eq!(first.pc_peer_id, restored.pc_peer_id);
}

async fn demo_app(dir: &Directory) -> (Desktop, Client) {
    demo_app_mode(dir, false).await
}
async fn demo_app_mode(dir: &Directory, no_vr: bool) -> (Desktop, Client) {
    let mut config = test_config(dir);
    config.demo = true;
    config.demo_no_vr = no_vr;
    // Occupied real input port proves demo startup never opens the VR receive socket.
    let occupied = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    config.osc_receive_port = occupied.local_addr().unwrap().port();
    let fixture = Directory::new();
    let (linked, _phone) = Device::new(&test_config(&fixture), keypair());
    let app = Desktop::start(config).await.unwrap();
    assert_eq!(app.osc_receive_addr.port(), 0);
    let client = Client {
        admin: app.admin_addr,
        linked,
    };
    let deadline = Instant::now() + patience(4);
    loop {
        let status = client.admin("GET", "/api/admin/status", json!(null));
        if status["cameras"].as_array().is_some_and(|c| c.len() == 3) {
            assert_eq!(status["demo"], true);
            assert_eq!(status["osc"]["disabled_reason"], "demo");
            assert_eq!(status["osc"]["sending"], false);
            for (i, c) in status["cameras"].as_array().unwrap().iter().enumerate() {
                assert_eq!(c["source"], "demo");
                assert_eq!(c["label"], format!("デモカメラ {}", i + 1));
                assert_eq!(c["calibration"]["state"], "none");
            }
            break;
        }
        assert!(Instant::now() < deadline, "demo sources did not register");
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    (app, client)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn demo_preview_http_calibration_truth_and_isolation() {
    let dir = Directory::new();
    let real_data = dir.0.join("data");
    std::fs::create_dir_all(&real_data).unwrap();
    std::fs::write(
        real_data.join("config.json"),
        b"real settings stay untouched",
    )
    .unwrap();
    let (app, client) = demo_app(&dir).await;
    assert!(app.control.preview.read().unwrap().is_none());
    client.admin("GET", "/api/admin/preview", json!(null));
    tokio::time::sleep(Duration::from_millis(100)).await;
    let initial = client.admin("GET", "/api/admin/preview", json!(null));
    assert_eq!(initial["world"], "provisional");
    assert_eq!(initial["provisional"]["reason"], "uncalibrated");
    assert!(
        initial["joints"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|j| j["mode"] == "Provisional")
            .count()
            >= 10
    );
    assert!(
        initial["trackers"]
            .as_array()
            .unwrap()
            .iter()
            .all(|t| t["quality"] == "Lost")
    );
    assert_eq!(initial["views"].as_array().unwrap().len(), 3);
    client.admin("POST", "/api/admin/demo/calibrate", json!(null));
    let deadline = Instant::now() + patience(6);
    let mut passed = false;
    while Instant::now() < deadline {
        let value = client.admin("GET", "/api/admin/preview", json!(null));
        assert_eq!(value["joints"].as_array().unwrap().len(), 25);
        let mut square = 0.0;
        let mut count = 0;
        for (i, joint) in value["joints"].as_array().unwrap().iter().enumerate() {
            if let (Some(p), Some(truth)) = (
                joint["position"].as_array(),
                value["truth"]["joints"][i].as_array(),
            ) {
                square += (0..3)
                    .map(|axis| (p[axis].as_f64().unwrap() - truth[axis].as_f64().unwrap()).powi(2))
                    .sum::<f64>();
                count += 1;
            }
        }
        if value["world"] == "vr" && count >= 10 && (square / count as f64).sqrt() < 0.10 {
            assert_eq!(value["cameras"].as_array().unwrap().len(), 3);
            assert_eq!(value["demo"], true);
            passed = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    assert!(
        passed,
        "demo did not produce at least ten joints within the 0.10m truth gate"
    );
    for _ in 0..30 {
        client.admin("GET", "/api/admin/preview", json!(null));
        let status = client.admin("GET", "/api/admin/status", json!(null));
        assert_eq!(status["osc"]["disabled_reason"], "demo");
        assert_eq!(status["osc"]["sending"], false);
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    app.stop().await;
    assert_eq!(
        std::fs::read(real_data.join("config.json")).unwrap(),
        b"real settings stay untouched"
    );
    assert!(real_data.join("demo").exists());
    assert!(!real_data.join("calibration").exists());
    assert!(!real_data.join("link").exists());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn demo_vr_calibration_collects_from_normal_inputs() {
    let dir = Directory::new();
    let (app, client) = demo_app(&dir).await;
    client.admin("POST", "/api/admin/vr-calibration/start", json!(null));
    let deadline = Instant::now() + patience(5);
    loop {
        let status = client.admin("GET", "/api/admin/vr-calibration/status", json!(null));
        // Status is a periodically refreshed snapshot; it may still be idle right after start.
        if status["phase"] == "idle" && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(20)).await;
            continue;
        }
        assert_eq!(status["phase"], "collecting");
        if status["progress"].as_array().is_some_and(|p| {
            p.len() == 3
                && p.iter().all(|c| {
                    c["samples"]
                        .as_array()
                        .is_some_and(|s| s.iter().all(|n| n.as_u64().is_some_and(|n| n >= 10)))
                })
        }) {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "demo VR calibration did not collect all three landmarks"
        );
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    client.admin("POST", "/api/admin/vr-calibration/cancel", json!(null));
    app.stop().await;
}

#[test]
fn demo_cli_never_loads_or_saves_real_configuration() {
    let dir = Directory::new();
    std::fs::write(dir.0.join("config.json"), b"real settings").unwrap();
    let config::Cli::Run { config, .. } = config::parse_cli([
        "--data-dir".into(),
        dir.0.to_string_lossy().into_owned(),
        "--demo".into(),
        "--no-download".into(),
    ])
    .unwrap() else {
        panic!("expected run")
    };
    assert!(config.demo);
    assert!(config::HELP.contains("--demo"));
    config.save().unwrap();
    assert_eq!(
        std::fs::read(dir.0.join("config.json")).unwrap(),
        b"real settings"
    );
    assert!(serde_json::to_value(config).unwrap().get("demo").is_none());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn signaling_failure_keeps_loopback_admin_available() {
    let dir = Directory::new();
    let mut config = test_config(&dir);
    config.admin_ui_dir = None;
    // Custom model paths make the explicit setup worker stop before any network access.
    config.ort_dylib = Some(dir.0.join("custom-runtime.dll"));
    config.model_manifest = Some(dir.0.join("custom-model.json"));
    let (linked, phone) = Device::new(&config, keypair());
    let app = Desktop::start_inner(config, Some(linked.clone()))
        .await
        .unwrap();
    let client = Client {
        admin: app.admin_addr,
        linked: linked.clone(),
    };
    assert_eq!(
        client
            .request("POST", "/api/admin/demo/calibrate", json!(null))
            .0,
        400
    );
    phone
        .inbound
        .send(RawEvent::Signaling {
            state: mocap_transport_mistlib::SignalingState::PeerConnectionTimeout,
        })
        .await
        .unwrap();
    let deadline = Instant::now() + patience(2);
    while linked.link_status().signaling != "failed" && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(linked.link_status().signaling, "failed");
    tokio::task::spawn_blocking(move || {
        for (path, content_type) in [
            ("/", "text/html"),
            ("/app.js", "javascript"),
            ("/copy.js", "text/javascript; charset=utf-8"),
            ("/avatar.js", "text/javascript; charset=utf-8"),
            ("/retarget.js", "text/javascript; charset=utf-8"),
            ("/vendor/vrm-runtime.js", "text/javascript; charset=utf-8"),
        ] {
            let (code, headers, body) = client.request("GET", path, json!(null));
            assert_eq!(code, 200);
            assert!(headers.to_ascii_lowercase().contains(content_type));
            assert!(
                headers
                    .to_ascii_lowercase()
                    .contains("cache-control: no-store")
            );
            assert!(!body["text"].as_str().unwrap().is_empty());
        }
        let state = client.admin("GET", "/api/admin/state", json!(null));
        assert_eq!(state["pairing_open"], false);
        let deadline = Instant::now() + patience(2);
        loop {
            let status = client.admin("GET", "/api/admin/status", json!(null));
            assert_eq!(status["setup"]["auto_download_models"], false);
            assert!(status["setup"]["download"].is_null());
            assert!(status["setup"]["download_error"].is_null());
            assert_eq!(
                status["placement"],
                json!({"state":"unavailable","hints":[]})
            );
            assert!(status["alignment"]["progress"].is_null());
            assert_eq!(status["vr_calibration"]["phase"], "idle");
            assert_eq!(status["vr_space"]["state"], "pending");
            let link = &status["link"];
            if link["signaling"] == "failed" {
                break;
            }
            assert!(Instant::now() < deadline, "admin omitted signaling failure");
            std::thread::sleep(Duration::from_millis(20));
        }
        // Explicit requests are allowed with automatic download off (custom paths fail offline).
        let (code, _, body) = client.request("POST", "/api/admin/setup/download", json!(null));
        assert_eq!(code, 202);
        assert!(body["started"].is_boolean());
        for route in [
            "/api/admin/vr-calibration/status",
            "/api/admin/floor/status",
            "/api/admin/vr-space/status",
        ] {
            let body = client.admin("GET", route, json!(null));
            assert!(body.get("phase").is_some() || body.get("state").is_some());
            assert!(!body.to_string().contains("offsets_m"));
        }
        for route in [
            "/api/admin/vr-calibration/start",
            "/api/admin/vr-calibration/finish",
            "/api/admin/vr-calibration/accept",
        ] {
            assert_eq!(client.request("POST", route, json!(null)).0, 400);
        }
        client.admin("POST", "/api/admin/vr-calibration/cancel", json!(null));
        assert_eq!(
            client
                .request("POST", "/api/admin/floor/manual", json!({"height_m":101.0}))
                .0,
            400
        );
    })
    .await
    .unwrap();
    app.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn paired_two_camera_link_alignment_osc_and_emergency_stop() {
    let dir = Directory::new();
    let mut config = test_config(&dir);
    let key = keypair();
    let id = device_id(&key);
    let mut cameras = rig::ring(2, 3.0, 1.3, 1.75, Resolution::Hd720).unwrap();
    for (index, camera) in cameras.iter_mut().enumerate() {
        camera.key = CameraKey {
            device: id,
            index: index as u32,
        };
    }
    config.camera_configurations = cameras.iter().map(configuration).collect();
    let osc = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    osc.set_read_timeout(Some(Duration::from_millis(100)))
        .unwrap();
    config.manual_target = Some(osc.local_addr().unwrap());
    let (linked, mut phone) = Device::new(&config, key);
    let app = Desktop::start_inner(config.clone(), Some(linked.clone()))
        .await
        .unwrap();
    let client = Client {
        admin: app.admin_addr,
        linked,
    };
    let receive = app.osc_receive_addr;
    let ticks = app.control.ticks.clone();
    let control = app.control.clone();
    tokio::task::spawn_blocking(move || {
        client.pair(&mut phone);let session=phone.wire_session;let authenticated_id=id.0;let id=id.0.to_string();hello(&mut phone);
        assert_ne!(session,authenticated_id);assert!(session>9_007_199_254_740_992);
        let restored=link::Installation::load(&config).unwrap();assert!(restored.authority.approved().unwrap().contains_key(&authenticated_id));
        let calibration_control=pb::CalibrationControl {camera_index:0,camera_epoch:1,enabled:false,board:None,max_rate_hz:10.0};
        assert!(control.device_tx.send(DeviceId(authenticated_id),pb::envelope::Body::CalibrationControl(calibration_control.clone())));
        assert!(!control.device_tx.send(DeviceId(authenticated_id^1),pb::envelope::Body::CalibrationControl(calibration_control.clone())));
        let deadline=Instant::now()+patience(2);
        while phone.calibration_controls.is_empty() && Instant::now()<deadline {phone.pump(Duration::from_millis(10));}
        assert_eq!(phone.calibration_controls,[calibration_control]);

        for camera in &cameras {phone.send(wire(pb::envelope::Body::CameraDescriptor(descriptor(camera)))).unwrap();client.admin("POST",&format!("/api/admin/calibration/{}:{}/import",id,camera.key.index),serde_json::to_value(profile(camera)).unwrap());}
        let initial=client.admin("GET","/api/admin/status",json!(null));assert_eq!(initial["osc"]["sending"],false);assert_eq!(initial["alignment"]["state"],"none");
        let peers=initial["privacy"]["authenticated_peers"].as_array().unwrap();assert_eq!(peers.len(),1);assert_eq!(peers[0]["path"],"unknown");assert_eq!(peers[0]["label"],"synthetic device");
        assert_eq!(client.request("GET","/",json!(null)).2["text"],"local admin UI");
        let transform=RigidTransform {rotation:Quat::from_axis_angle(&Vec3::y_axis(),0.3),translation:Vec3::new(0.4,0.1,-0.2)};
        let points=[[0.0,0.0,0.0],[0.4,0.0,0.0],[0.0,0.4,0.0],[0.3,0.2,0.0]];let tip=Vec3::new(0.0,0.0,0.1);
        client.admin("POST","/api/admin/alignment/start",json!({"tip_offset_m":[0.0,0.0,0.1],"points":points.iter().enumerate().map(|(i,p)|json!({"id":format!("p{i}"),"board_xyz_m":p})).collect::<Vec<_>>(),"validation_point_ids":["p3"]}));
        for (i,point) in points.iter().enumerate() {for _ in 0..3 {
            let world=mocap_calibration::session::board_point_to_world(Point3::from(Vec3::from(*point)));
            let pose=Pose3 {position:transform.transform_point(&world).coords-transform.rotation*tip,rotation:transform.rotation};
            // Sampling rejects a stale or reused UDP sample. Wait for a fresh
            // packet to reach the engine without assuming scheduler timing.
            let deadline=Instant::now()+patience(2);
            loop {
                send_vr(receive,pose);std::thread::sleep(Duration::from_millis(35));
                let (status,_,body)=client.request("POST","/api/admin/alignment/sample",json!({"point_id":format!("p{i}"),"hand":"right"}));
                if status==200 {break;}
                assert_eq!(status,400,"alignment sample: {body}");
                assert!(Instant::now()<deadline,"fresh UDP wrist sample never reached alignment: {body}");
            }
        }}
        let deadline = Instant::now() + patience(2);
        loop {
            let status = client.admin("GET", "/api/admin/status", json!(null));
            let progress = &status["alignment"]["progress"];
            if progress["ready"] == true {
                assert_eq!(status["alignment"]["method"], "contact");
                for (i, point) in points.iter().enumerate() {
                    assert_eq!(progress["points"][i], json!({"id":format!("p{i}"),"board_xyz_m":point,
                        "validation":i==3,"samples_left":0,"samples_right":3}));
                }
                assert_eq!(client.admin("GET", "/api/admin/status", json!(null))["alignment"]["progress"], *progress);
                break;
            }
            assert!(Instant::now() < deadline, "contact progress never became ready: {status}");
            std::thread::sleep(Duration::from_millis(20));
        }
        client.admin("POST","/api/admin/alignment/finish",json!(null));
        // Feed time replies and fresh projections while synchronization converges.
        let started=Instant::now();let mut sequence=0;let mut synchronized=false;
        while started.elapsed()<patience(20) {
            phone.pump(Duration::from_millis(10));
            sequence+=1;let now=HostClock::now();for camera in &cameras {
                phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(camera,session,sequence,now)))).unwrap();
            }
            if sequence%30==0 {
                let status=client.admin("GET","/api/admin/status",json!(null));
                let admitted=status["cameras"].as_array().unwrap();synchronized=admitted.len()==2 && admitted.iter().all(|c|c["weight"].as_f64().unwrap()>0.8) && status["trackers"].as_array().unwrap().iter().all(|tracker|tracker["mode"]=="MultiView");
                if synchronized {break;}
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(synchronized,"clock and camera gates never admitted synthetic streams: {}",client.admin("GET","/api/admin/status",json!(null)));
        // Let stateful fusion filters settle after both camera gates open.
        for _ in 0..30 {phone.pump(Duration::from_millis(10));sequence+=1;let now=HostClock::now();for camera in &cameras {phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(camera,session,sequence,now)))).unwrap();}std::thread::sleep(Duration::from_millis(20));}
        // Discard startup packets produced while only one camera was admitted.
        let mut bytes=[0;4096];osc.set_nonblocking(true).unwrap();while osc.recv(&mut bytes).is_ok() {}osc.set_nonblocking(false).unwrap();
        let deadline=Instant::now()+patience(2);let mut positions=BTreeMap::new();let mut rotations=BTreeMap::new();
        while Instant::now()<deadline && (positions.len()!=3 || rotations.len()!=3) {
            let now=HostClock::now();sequence+=1;for camera in &cameras{phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(camera,session,sequence,now)))).unwrap();}
            if let Ok(len)=osc.recv(&mut bytes) {let (_,packet)=rosc::decoder::decode_udp(&bytes[..len]).unwrap();if let OscPacket::Bundle(bundle)=packet {for packet in bundle.content {if let OscPacket::Message(m)=packet {
                let xyz=Vec3::from_fn(|i,_|match m.args[i] {OscType::Float(v)=>v as f64,_=>panic!("float expected")});
                let slot:u8=m.addr.split('/').nth(3).unwrap().parse().unwrap();if m.addr.ends_with("/position"){positions.insert(slot,xyz);}else if m.addr.ends_with("/rotation"){rotations.insert(slot,xyz);}
            }}}}
            // This fixture checks the three core slots; additional tracked regions may be emitted.
            positions.retain(|slot,_| (1..=3).contains(slot));rotations.retain(|slot,_| (1..=3).contains(slot));
        }
        assert_eq!(positions.len(),3);assert_eq!(rotations.len(),3);
        let truth=Motion::Stand.sample(&Skeleton::default(),0.0);
        let feet=[[Joint::LeftHeel,Joint::LeftBigToe,Joint::LeftSmallToe,Joint::LeftFootTip],[Joint::RightHeel,Joint::RightBigToe,Joint::RightSmallToe,Joint::RightFootTip]];
        let foot_center=|ids:[Joint;4]|(truth.joints[ids[0].index()]+ids[1..].iter().map(|j|truth.joints[j.index()]).sum::<Vec3>()/3.0)*0.5;
        let expected=[truth.trackers[0].pose.position,foot_center(feet[0]),foot_center(feet[1])];
        for (i,p) in expected.iter().enumerate() {
            let expected_position=coords::reflect_position(transform.transform_point(&Point3::from(*p)).coords);
            assert!((positions[&(i as u8+1)]-expected_position).norm()<0.025,"tracker {} position error: {} m",i+1,(positions[&(i as u8+1)]-expected_position).norm());
            let expected_rotation=coords::reflect_rotation(transform.rotation);
            assert!(coords::unity_rotation(rotations[&(i as u8+1)]).angle_to(&expected_rotation)<0.1,"tracker rotation differs from synthetic ground truth");
        }
        let status = client.admin("GET", "/api/admin/status", json!(null));
        assert!(status["alignment"]["progress"].is_null());
        for hint in status["placement"]["hints"].as_array().unwrap() {
            assert!(hint["joints"].as_array().unwrap().iter().all(serde_json::Value::is_string));
            assert_eq!(hint.as_object().unwrap().len(), 3);
        }
        let safe = status.to_string();
        for forbidden in ["position", "translation", "board_xyz", "#k="] { assert!(!safe.contains(forbidden)); }
        let metrics=client.admin("GET","/api/admin/metrics",json!(null));assert_eq!(metrics["schema_version"],1);
        client.admin("POST","/api/admin/output",json!({"enabled":false}));
        osc.set_nonblocking(true).unwrap();while osc.recv(&mut bytes).is_ok() {}osc.set_nonblocking(false).unwrap();osc.set_read_timeout(Some(Duration::from_millis(100))).unwrap();
        for _ in 0..4 {sequence+=1;for camera in &cameras{phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(camera,session,sequence,HostClock::now())))).unwrap();}}
        assert!(osc.recv(&mut bytes).is_err(),"OSC continued after emergency stop");
        // Flood authenticated ingestion and the bounded fusion mailbox together.
        let before=ticks.load(Ordering::Relaxed);let until=Instant::now()+Duration::from_millis(250);
        let payload=wire(pb::envelope::Body::Health(pb::Health {page_visible:true,track_live:true,..Default::default()}));
        while Instant::now()<until {
            if let Ok(bytes)=phone.link.as_mut().unwrap().seal(mocap_link::Delivery::Reliable,&payload,link::now()) {
                let _=phone.inbound.try_send(RawEvent::Message {peer_id:phone.peer.clone(),delivery:None,bytes:bytes.into()});
            }
            for _ in 0..128 {let _=control.input.try_send(engine::Input::Vr(Some(crate::VrSource::VrchatOsc), VrPoseSample {device:VrDevice::Head,pose:Pose3::identity(),received_at:HostClock::now()}));}
            std::thread::yield_now();
        }
        assert!(ticks.load(Ordering::Relaxed)-before>=5,"flood starved fusion ticks");
        phone.reconnect();
        let resumed_session=phone.wire_session;assert_ne!(resumed_session,session);
        phone.send(wire(pb::envelope::Body::CameraDescriptor(descriptor(&cameras[0])))).unwrap();
        phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(&cameras[0],resumed_session,1,HostClock::now())))).unwrap();
        phone.pump(Duration::from_millis(50));assert!(!phone.closed,"new resume session was rejected");
        phone.send(wire(pb::envelope::Body::Pose2dFrame(frame(&cameras[0],session,2,HostClock::now())))).unwrap();phone.wait_closed();
        phone.reconnect();phone.send(vec![1,2,3]).unwrap();phone.wait_closed();
        phone.reconnect();phone.send(wire(pb::envelope::Body::CameraDescriptor(descriptor(&cameras[0])))).unwrap();
        let mut bad=frame(&cameras[0],phone.wire_session,1,HostClock::now());bad.joints[0].u=f32::NAN;
        phone.send(wire(pb::envelope::Body::Pose2dFrame(bad))).unwrap();phone.wait_closed();
        phone.reconnect();
        assert!(matches!(phone.send(vec![0;mocap_link::MAX_PLAINTEXT+1]),Err(mocap_link::Error::TooLarge)));
        phone.raw(vec![0;mocap_link::MAX_FRAME+1]);
        let deadline=Instant::now()+patience(2);
        while client.linked.pairing_state(link::now()).unwrap().devices[0].connected && Instant::now()<deadline {std::thread::sleep(Duration::from_millis(10));}
        assert!(!client.linked.pairing_state(link::now()).unwrap().devices[0].connected);
        phone.reconnect();
        client.admin("DELETE",&format!("/api/admin/devices/{id}"),json!(null));
        phone.wait_closed();
        assert!(client.admin("GET","/api/admin/state",json!(null))["devices"].as_array().unwrap().is_empty());
        assert!(link::Installation::load(&config).unwrap().authority.approved().unwrap().is_empty());

    }).await.unwrap();
    app.stop().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn body_admin_demo_no_vr_states_height_failure_and_cancel() {
    let dir = Directory::new();
    let (app, client) = demo_app_mode(&dir, true).await;
    assert!(
        client.admin("GET", "/api/admin/status", json!(null))["vr_input"]["head_age_ms"].is_null()
    );
    for body in [
        json!({}),
        json!({"height_m":0.89}),
        json!({"height_m":2.31}),
        json!({"height_m":1.7,"extra":true}),
    ] {
        assert_eq!(
            client
                .request("POST", "/api/admin/body-calibration/start", body)
                .0,
            400
        );
    }
    client.admin(
        "POST",
        "/api/admin/body-calibration/start",
        json!({"height_m":1.7}),
    );
    let deadline = Instant::now() + patience(5);
    loop {
        let status = client.admin("GET", "/api/admin/body-calibration/status", json!(null));
        if status["phase"] == "collecting" {
            assert_eq!(status["height_m"], 1.7);
            break;
        }
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert_eq!(
        client
            .request("POST", "/api/admin/body-calibration/accept", json!(null))
            .0,
        400
    );
    assert_eq!(
        client
            .request("POST", "/api/admin/body-calibration/finish", json!(null))
            .0,
        202
    );
    loop {
        let status = client.admin("GET", "/api/admin/body-calibration/status", json!(null));
        if status["phase"] == "failed" {
            assert_eq!(status["result"]["passed"], false);
            assert!(
                !status["result"]["failed_gates"]
                    .as_array()
                    .unwrap()
                    .is_empty()
            );
            break;
        }
        assert!(
            Instant::now() < deadline,
            "body failure not published: {status}"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    client.admin("POST", "/api/admin/body-calibration/cancel", json!(null));
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_eq!(
        client.admin("GET", "/api/admin/body-calibration/status", json!(null))["phase"],
        "cancelled"
    );
    assert_eq!(
        client.admin("GET", "/api/admin/status", json!(null))["osc"]["sending"],
        false
    );
    app.stop().await;
}
