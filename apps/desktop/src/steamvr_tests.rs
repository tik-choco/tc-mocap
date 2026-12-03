use super::*;
use crate::{steamvr::FakePlatform, tests::Directory};
use mocap_steamvr_link::{DeviceFrame, DeviceSlot, Entry, Message, Pose, Quality, TrackerFrame};
use std::net::SocketAddr;
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{TcpStream, UdpSocket},
};

async fn read_tracker(socket: &UdpSocket) -> (TrackerFrame, SocketAddr) {
    let mut bytes = [0; mocap_steamvr_link::MAX_DATAGRAM];
    let (size, address) =
        tokio::time::timeout(Duration::from_secs(5), socket.recv_from(&mut bytes))
            .await
            .unwrap()
            .unwrap();
    let Message::Tracker(frame) = mocap_steamvr_link::decode(&bytes[..size]).unwrap() else {
        panic!("expected TrackerFrame");
    };
    (frame, address)
}

async fn head(socket: &UdpSocket, address: SocketAddr, seq: u32, ack_session: u64) {
    let mut bytes = Vec::new();
    mocap_steamvr_link::encode(
        &Message::Device(DeviceFrame {
            session: 4,
            seq,
            ack_session,
            driver_version: 42,
            driver_time_ns: 1234,
            devices: vec![Entry {
                slot: DeviceSlot::Head,
                quality: Quality::Good,
                pose: Some(Pose {
                    position: [0.1, 1.8, -0.2],
                    ..Pose::IDENTITY
                }),
            }],
            echoes: vec![],
        }),
        &mut bytes,
    )
    .unwrap();
    socket.send_to(&bytes, address).await.unwrap();
}

async fn status_when(control: &Control, predicate: impl Fn(&Value) -> bool) -> Value {
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let status = control.snapshots.read().unwrap().0.clone();
            if predicate(&status) {
                return status;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("engine status did not reach expected state")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn loopback_only_routes_selected_vr_input_and_invalidates_when_gated() {
    let directory = Directory::new();
    let fake = FakePlatform::new(&directory.0);
    let driver = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let config = Config {
        data_dir: directory.0.join("app"),
        steamvr_app_port: 0,
        steamvr_driver_port: driver.local_addr().unwrap().port(),
        ..Default::default()
    };
    fake.write_dll(b"driver");
    let package = fake.package(&config);
    package.change(true).unwrap();
    let link = steamvr::Link::bind(&config);
    let address = link.addr();
    let target = OscTarget::new();
    let sink = OscTrackerSink::bind_pcvr(false, target.clone(), Default::default()).unwrap();
    let output = steamvr::Output::new(link.clone(), package, &config);
    let (control, thread) = start(config, sink, target, output).unwrap();
    let input = control.clone();
    let receiver = tokio::spawn(async move { link.receive(input, false).await });

    head(&driver, address, 1, 0).await;
    let status = status_when(&control, |v| v["steamvr"]["driver_connected"] == true).await;
    assert_eq!(status["steamvr"]["driver_version"], 42);
    assert!(status["vr_input"]["head_age_ms"].is_null());
    assert_eq!(status["steamvr"]["disabled_reason"], "disabled");
    assert!(
        tokio::time::timeout(Duration::from_millis(50), driver.readable())
            .await
            .is_err()
    );

    let changed = control
        .request(Action::SetVrSource(VrSource::Steamvr, true))
        .await
        .unwrap();
    assert_eq!(changed["disabled_reason"], "vr_not_available");
    let (invalid, from) = read_tracker(&driver).await;
    assert_eq!(from, address);
    assert_eq!(invalid.trackers.len(), 3);
    assert!(invalid.trackers.iter().all(|e| e.pose.is_none()));
    head(&driver, address, 1, invalid.session).await; // duplicate
    head(&driver, address, 2, invalid.session ^ 1).await; // wrong acknowledgement
    let status = status_when(&control, |v| v["osc"]["disabled_reason"] == "steamvr_mode").await;
    assert!(status["vr_input"]["head_age_ms"].is_null());
    head(&driver, address, 2, invalid.session).await;
    let status = status_when(&control, |v| v["vr_input"]["head_age_ms"].is_number()).await;
    assert_eq!(status["osc"]["disabled_reason"], "steamvr_mode");
    assert_eq!(status["steamvr"]["disabled_reason"], "alignment_required");
    assert!(
        read_tracker(&driver)
            .await
            .0
            .trackers
            .iter()
            .all(|e| e.pose.is_none())
    );

    control.output.store(false, Ordering::Release);
    let status = status_when(&control, |v| {
        v["steamvr"]["disabled_reason"] == "emergency_stop"
    })
    .await;
    assert_eq!(status["osc"]["disabled_reason"], "emergency_stop");
    control
        .request(Action::SetVrSource(VrSource::VrchatOsc, false))
        .await
        .unwrap();
    head(&driver, address, 3, invalid.session).await;
    let status = status_when(&control, |v| v["steamvr"]["enabled"] == false).await;
    assert!(status["vr_input"]["head_age_ms"].is_null());

    control.stop.store(true, Ordering::Release);
    receiver.abort();
    let _ = receiver.await;
    thread.join().unwrap();
}

#[test]
fn source_switch_drops_mismatched_profiles_and_rejects_stale_vr() {
    let dir = Directory::new();
    let mut profiles = crate::demo::profiles(VrSource::VrchatOsc).unwrap();
    let profile = profiles.remove(0);
    let key = profile.configuration.camera;
    let config = Config {
        data_dir: dir.0.clone(),
        camera_configurations: vec![profile.configuration.clone()],
        ..Default::default()
    };
    calib::persist(&config, &profile).unwrap();
    let mut engine = Engine::new(config.clone());
    engine
        .apply(Action::CameraReady(
            key,
            SessionId(1),
            CameraEpoch(1),
            ClockId(2),
            true,
        ))
        .unwrap();
    engine
        .apply(Action::Import(key, Box::new(profile.clone())))
        .unwrap();
    assert!(engine.installed.contains(&key));
    let sample = VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3::identity(),
        received_at: HostClock::now(),
    };
    engine.input(Input::Vr(Some(VrSource::VrchatOsc), sample));
    assert_eq!(engine.vr[0], Some(sample));

    let changed_at = HostTime(sample.received_at.0 + 1);
    engine
        .switch_vr_source(VrSource::Steamvr, changed_at)
        .unwrap();
    assert_eq!(engine.vr, [None; 3]);
    assert!(engine.alignment_transform().is_none() && engine.space_status.is_none());
    assert!(!engine.installed.contains(&key) && !engine.profiles.contains_key(&key));
    assert!(engine.source_recalibration_required);
    assert!(
        engine
            .apply(Action::Import(key, Box::new(profile.clone())))
            .is_err()
    );
    assert!(
        engine
            .apply(Action::Restore(Box::new(profile.clone())))
            .is_err()
    );
    assert!(config.data_dir.join("calibration").exists());
    engine.input(Input::Vr(Some(VrSource::Steamvr), sample));
    assert!(engine.vr[0].is_none());
    engine.input(Input::Vr(
        Some(VrSource::Steamvr),
        VrPoseSample {
            received_at: changed_at,
            ..sample
        },
    ));
    assert_eq!(
        engine.vr_output_gate(changed_at, false, false),
        Some("recalibration_required")
    );

    let mut legacy = serde_json::to_value(&profile).unwrap();
    legacy.as_object_mut().unwrap().remove("vr_source");
    legacy["vr_anchored"]
        .as_object_mut()
        .unwrap()
        .remove("vr_source");
    let legacy: CalibrationProfile = serde_json::from_value(legacy).unwrap();
    legacy.validate().unwrap();
    assert_eq!(legacy.vr_anchored.unwrap().vr_source, VrSource::VrchatOsc);
    let mut steam = profile;
    steam.vr_source = VrSource::Steamvr;
    let metadata = steam.vr_anchored.as_mut().unwrap();
    metadata.vr_source = VrSource::Steamvr;
    metadata.offsets_m[1].x = 0.20;
    steam.validate().unwrap();
    steam.vr_source = VrSource::VrchatOsc;
    steam.vr_anchored.as_mut().unwrap().vr_source = VrSource::VrchatOsc;
    assert!(steam.validate().is_err());
}

async fn request(
    address: SocketAddr,
    method: &str,
    path: &str,
    headers: &str,
    body: &str,
) -> (u16, Value) {
    let mut stream = TcpStream::connect(address).await.unwrap();
    let request = format!(
        "{method} {path} HTTP/1.1\r\nHost: {address}\r\n{headers}Content-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(request.as_bytes()).await.unwrap();
    let mut bytes = Vec::new();
    tokio::time::timeout(Duration::from_secs(5), stream.read_to_end(&mut bytes))
        .await
        .unwrap()
        .unwrap();
    let end = bytes.windows(4).position(|p| p == b"\r\n\r\n").unwrap();
    let header = std::str::from_utf8(&bytes[..end]).unwrap();
    let code = header.split_whitespace().nth(1).unwrap().parse().unwrap();
    (
        code,
        serde_json::from_slice(&bytes[end + 4..]).unwrap_or(Value::Null),
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn steamvr_routes_use_admin_guards_and_demo_outputs_to_loopback() {
    let directory = Directory::new();
    let fake = FakePlatform::new(&directory.0);
    let driver = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let config = Config {
        data_dir: directory.0.join("app"),
        demo: true,
        admin_port: 0,
        steamvr_app_port: 0,
        steamvr_driver_port: driver.local_addr().unwrap().port(),
        ..Default::default()
    };
    let saved_config = config.data_dir.join("demo/config.json");
    let app = crate::Desktop::start_with_steamvr(config, None, |config| fake.package(config))
        .await
        .unwrap();
    let address = app.admin_addr;
    let admin = "X-Mocap-Admin: 1\r\n";
    let mutation = format!("{admin}Origin: http://{address}\r\n");
    let path = "/api/admin/steamvr";
    let install = "/api/admin/steamvr/install";
    let uninstall = "/api/admin/steamvr/uninstall";
    assert_eq!(request(address, "GET", path, "", "").await.0, 403);
    assert_eq!(
        request(address, "PUT", path, admin, r#"{"enabled":true}"#)
            .await
            .0,
        403
    );
    let (code, status) = request(address, "GET", path, admin, "").await;
    assert_eq!(code, 200);
    assert_eq!(
        status,
        json!({
            "enabled": false, "installed": false, "registered": false,
            "steamvr_found": true, "steamvr_running": false, "restart_required": false,
            "driver_connected": false, "driver_version": null,
            "device_age_ms": {"head":null,"left_hand":null,"right_hand":null},
            "echo_error_mm": null, "sending": false, "rate_hz": 60,
            "disabled_reason": "disabled", "last_error": null,
        })
    );
    assert_eq!(
        request(address, "GET", "/api/admin/status", admin, "")
            .await
            .1["steamvr"],
        status
    );
    assert_eq!(
        request(address, "POST", install, &mutation, "").await,
        (404, json!({"error":"dll_missing"}))
    );

    fake.write_dll(b"driver");
    fake.pid.store(7, Ordering::Relaxed);
    assert_eq!(
        request(address, "POST", install, &mutation, "").await,
        (409, json!({"error":"steamvr_running"}))
    );
    fake.pid.store(0, Ordering::Relaxed);
    let (code, installed) = request(address, "POST", install, &mutation, "").await;
    assert_eq!(code, 200);
    assert_eq!(installed["installed"], true);
    assert_eq!(installed["registered"], true);

    let (code, enabled) = request(address, "PUT", path, &mutation, r#"{"enabled":true}"#).await;
    assert_eq!(code, 200);
    assert_eq!(enabled["disabled_reason"], "driver_not_connected");
    let persisted: Config = serde_json::from_slice(&std::fs::read(saved_config).unwrap()).unwrap();
    assert_eq!(persisted.vr_source, VrSource::Steamvr);
    let (invalid, peer) = read_tracker(&driver).await;
    assert!(invalid.trackers.iter().all(|e| e.pose.is_none()));
    assert_eq!(
        request(address, "POST", "/api/admin/demo/calibrate", &mutation, "")
            .await
            .0,
        200
    );

    let mut seq = 0;
    let mut valid = false;
    let deadline = Instant::now() + Duration::from_secs(8);
    while Instant::now() < deadline {
        head(&driver, peer, seq, invalid.session).await;
        seq += 1;
        if read_tracker(&driver)
            .await
            .0
            .trackers
            .iter()
            .any(|e| e.pose.is_some())
        {
            valid = true;
            break;
        }
    }
    assert!(
        valid,
        "calibrated synthetic observations should reach the driver"
    );
    let status = status_when(&app.control, |v| v["steamvr"]["sending"] == true).await;
    assert_eq!(status["osc"]["disabled_reason"], "steamvr_mode");
    assert_eq!(status["steamvr"]["driver_version"], 42);

    fake.pid.store(7, Ordering::Relaxed);
    assert_eq!(
        request(address, "POST", uninstall, &mutation, "").await.0,
        409
    );
    fake.pid.store(0, Ordering::Relaxed);
    let (code, removed) = request(address, "POST", uninstall, &mutation, "").await;
    assert_eq!(code, 200);
    assert_eq!(removed["installed"], false);
    assert_eq!(removed["registered"], false);
    app.stop().await;
}
