use mocap_core::{
    HostClock, HostTime, Pose3, Quat, TrackerPose, TrackerRole, TrackerSink, TrackingMode,
    TrackingQuality, Vec3, VrDevice, VrPoseSource,
};
use mocap_vrchat_bridge::{
    AddressPolicy, BridgeError, OscTarget, coords,
    osc_in::{OscPoseReceiver, decode_poses},
    osc_out::{LostPolicy, OscTrackerSink, OutputConfig, encode_trackers},
    oscquery::{OscQueryService, ServiceConfig, address_tree, fetch_host_info, parse_host_info},
};
use rosc::{OscBundle, OscMessage, OscPacket, OscTime, OscType};
use std::{
    collections::BTreeMap,
    net::{IpAddr, Ipv4Addr, SocketAddr},
    time::Duration,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::TcpStream,
    sync::oneshot,
    time::timeout,
};

fn tracker(role: TrackerRole) -> TrackerPose {
    TrackerPose {
        role,
        pose: Pose3 {
            position: Vec3::new(1., 2., -3.),
            rotation: coords::reflect_rotation(coords::unity_rotation(Vec3::new(30., 90., 45.))),
        },
        quality: TrackingQuality::Good,
        rotation_quality: TrackingQuality::Good,
        mode: TrackingMode::MultiView,
        time: HostTime(42),
        observation_age_s: 0.,
    }
}

fn pose_message(address: &str, position: [f32; 3]) -> OscPacket {
    OscPacket::Message(OscMessage {
        addr: address.into(),
        args: position
            .into_iter()
            .chain([30., 90., 45.])
            .map(OscType::Float)
            .collect(),
    })
}

fn bundle(content: Vec<OscPacket>) -> Vec<u8> {
    rosc::encoder::encode(&OscPacket::Bundle(OscBundle {
        timetag: OscTime {
            seconds: 3_000_000_000,
            fractional: 12345,
        },
        content,
    }))
    .expect("test bundle")
}

#[test]
fn bundle_encode_goldens_mapping_and_time_validation() {
    let poses = [
        tracker(TrackerRole::Hip),
        tracker(TrackerRole::LeftFoot),
        tracker(TrackerRole::RightFoot),
    ];
    let bytes = encode_trackers(HostTime(42), &poses, &OutputConfig::default()).expect("encode");
    assert_eq!(&bytes[..16], b"#bundle\0\0\0\0\0\0\0\0\x01");
    let (remaining, OscPacket::Bundle(decoded)) =
        rosc::decoder::decode_udp(&bytes).expect("decode")
    else {
        panic!("bundle expected");
    };
    assert!(remaining.is_empty());
    assert_eq!(decoded.content.len(), 6);
    for (i, pair) in decoded.content.chunks_exact(2).enumerate() {
        for (packet, suffix, values) in [
            (&pair[0], "position", [1., 2., 3.]),
            (&pair[1], "rotation", [30., 90., 45.]),
        ] {
            let OscPacket::Message(message) = packet else {
                panic!("message expected");
            };
            assert_eq!(
                message.addr,
                format!("/tracking/trackers/{}/{suffix}", i + 1)
            );
            assert_eq!(
                message.args,
                values.into_iter().map(OscType::Float).collect::<Vec<_>>()
            );
            assert!(!message.addr.contains("/head/"));
        }
    }
    let config = OutputConfig {
        tracker_ids: BTreeMap::from([(TrackerRole::Hip, 2), (TrackerRole::LeftFoot, 1)]),
        ..Default::default()
    };
    let remapped = encode_trackers(HostTime(42), &poses[..1], &config).expect("remap");
    let (_, OscPacket::Bundle(decoded)) = rosc::decoder::decode_udp(&remapped).expect("decode")
    else {
        panic!("bundle");
    };
    let OscPacket::Message(message) = &decoded.content[0] else {
        panic!("message");
    };
    assert_eq!(message.addr, "/tracking/trackers/2/position");
    assert!(encode_trackers(HostTime(43), &poses, &config).is_err());
    assert!(encode_trackers(HostTime(42), &[poses[0], poses[0]], &config).is_err());
}

#[test]
fn lost_trackers_are_not_held_and_invalid_poses_rejected() {
    let mut lost = tracker(TrackerRole::Hip);
    lost.quality = TrackingQuality::Lost;
    let foot = tracker(TrackerRole::LeftFoot);
    let bytes =
        encode_trackers(HostTime(42), &[lost, foot], &OutputConfig::default()).expect("encode");
    let (_, OscPacket::Bundle(decoded)) = rosc::decoder::decode_udp(&bytes).expect("decode") else {
        panic!("bundle");
    };
    assert_eq!(decoded.content.len(), 2);
    let config = OutputConfig {
        lost_policy: LostPolicy::StopBatch,
        ..Default::default()
    };
    assert!(
        encode_trackers(HostTime(42), &[lost, foot], &config)
            .expect("stop")
            .is_empty()
    );
    lost.quality = TrackingQuality::Good;
    lost.rotation_quality = TrackingQuality::Lost;
    assert!(
        encode_trackers(HostTime(42), &[lost], &OutputConfig::default())
            .expect("lost rotation")
            .is_empty()
    );
    let mut invalid = foot;
    for value in [f64::NAN, f64::INFINITY, f64::MAX] {
        invalid.pose.position.x = value;
        assert!(encode_trackers(HostTime(42), &[invalid], &OutputConfig::default()).is_err());
    }
    let config = OutputConfig {
        tracker_ids: BTreeMap::from([(TrackerRole::Hip, 2)]),
        ..Default::default()
    };
    assert!(encode_trackers(HostTime(42), &[foot], &config).is_err());
}

#[test]
fn receiver_checks_types_finiteness_unknown_addresses_and_nesting() {
    let valid = pose_message("/tracking/vrsystem/head/pose", [1., 2., 3.]);
    let mut unknown = pose_message("/ignored", [1., 2., 3.]);
    if let OscPacket::Message(message) = &mut unknown {
        message.args = vec![OscType::Int(1)];
    }
    let samples =
        decode_poses(&bundle(vec![unknown, valid.clone()]), HostTime(7)).expect("unknown ignored");
    assert_eq!(samples.len(), 1);
    assert_eq!(samples[0].received_at, HostTime(7));
    assert_eq!(samples[0].pose.position, Vec3::new(1., 2., -3.));
    for invalid in [
        OscType::Int(1),
        OscType::Double(1.),
        OscType::Float(f32::NAN),
        OscType::Float(f32::INFINITY),
    ] {
        let mut packet = valid.clone();
        if let OscPacket::Message(message) = &mut packet {
            message.args[0] = invalid;
        }
        assert!(decode_poses(&bundle(vec![valid.clone(), packet]), HostTime(7)).is_err());
    }
    let mut nested = valid;
    for _ in 0..10 {
        nested = OscPacket::Bundle(OscBundle {
            timetag: (0, 1).into(),
            content: vec![nested],
        });
    }
    let bytes = rosc::encoder::encode(&nested).expect("encode nested");
    assert!(decode_poses(&bytes, HostTime(7)).is_err());
    assert!(decode_poses(&[0; 8193], HostTime(7)).is_err());
    let mut nested_array = OscType::Float(1.);
    for _ in 0..10 {
        nested_array = OscType::Array(rosc::OscArray {
            content: vec![nested_array],
        });
    }
    let unknown = OscPacket::Message(OscMessage {
        addr: "/ignored".into(),
        args: vec![nested_array],
    });
    assert!(decode_poses(&bundle(vec![unknown]), HostTime(7)).is_err());
    let mut bytes = bundle(vec![]);
    bytes.extend_from_slice(&[0, 0, 0]);
    assert!(decode_poses(&bytes, HostTime(7)).is_err());
}

#[tokio::test]
async fn loopback_udp_roundtrip_and_latest_source() {
    let receiver = OscPoseReceiver::bind_loopback(0).await.expect("receiver");
    let sender = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .await
        .expect("sender");
    let start = HostClock::now();
    let bytes = bundle(vec![
        pose_message("/tracking/vrsystem/head/pose", [1., 2., 3.]),
        pose_message("/tracking/vrsystem/leftwrist/pose", [4., 5., 6.]),
        pose_message("/tracking/vrsystem/rightwrist/pose", [7., 8., 9.]),
    ]);
    sender
        .send_to(&bytes, receiver.local_addr().expect("address"))
        .await
        .expect("send");
    assert_eq!(
        timeout(Duration::from_secs(2), receiver.receive_once())
            .await
            .expect("receive timeout")
            .expect("receive"),
        3
    );
    for (device, xyz) in [
        (VrDevice::Head, [1., 2., -3.]),
        (VrDevice::LeftWrist, [4., 5., -6.]),
        (VrDevice::RightWrist, [7., 8., -9.]),
    ] {
        let sample = VrPoseSource::latest(&receiver, device).expect("latest");
        assert_eq!(sample.pose.position, Vec3::from(xyz));
        assert!(sample.received_at >= start && sample.received_at <= HostClock::now());
        let expected = coords::reflect_rotation(coords::unity_rotation(Vec3::new(30., 90., 45.)));
        assert!(sample.pose.rotation.angle_to(&expected) < 1e-9);
    }
    let updated = bundle(vec![pose_message(
        "/tracking/vrsystem/head/pose",
        [2., 3., 4.],
    )]);
    sender
        .send_to(&updated, receiver.local_addr().expect("address"))
        .await
        .expect("send");
    timeout(Duration::from_secs(2), receiver.receive_once())
        .await
        .expect("timeout")
        .expect("receive");
    assert_eq!(
        receiver
            .latest(VrDevice::Head)
            .expect("latest")
            .pose
            .position
            .x,
        2.
    );
    // A malformed bundle is rejected atomically, preserving the last valid sample.
    let invalid = bundle(vec![
        pose_message("/tracking/vrsystem/head/pose", [99., 3., 4.]),
        pose_message("/tracking/vrsystem/leftwrist/pose", [f32::NAN, 0., 0.]),
    ]);
    sender
        .send_to(&invalid, receiver.local_addr().expect("address"))
        .await
        .expect("send");
    assert!(
        timeout(Duration::from_secs(2), receiver.receive_once())
            .await
            .expect("timeout")
            .is_err()
    );
    assert_eq!(
        receiver
            .latest(VrDevice::Head)
            .expect("latest")
            .pose
            .position
            .x,
        2.
    );
    receiver.clear().expect("clear");
    assert!(receiver.latest(VrDevice::Head).is_none());
}

#[tokio::test]
async fn sink_rate_limit_expiry_and_dynamic_target() {
    let receiver = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .await
        .expect("receiver");
    let target = OscTarget::new();
    target
        .update(
            receiver.local_addr().expect("address"),
            &AddressPolicy::loopback(),
            Duration::from_secs(5),
        )
        .expect("target");
    let config = OutputConfig {
        rate_hz: 1,
        ..Default::default()
    };
    let mut sink = OscTrackerSink::bind_pcvr(false, target.clone(), config).expect("sink");
    assert!(sink.local_addr().expect("bind").ip().is_loopback());
    sink.send(HostTime(42), &[tracker(TrackerRole::Hip)])
        .expect("send");
    let mut buffer = [0; 4096];
    let (_, source) = timeout(Duration::from_secs(2), receiver.recv_from(&mut buffer))
        .await
        .expect("timeout")
        .expect("recv");
    assert!(source.ip().is_loopback());
    sink.send(HostTime(42), &[tracker(TrackerRole::Hip)])
        .expect("rate limited");
    assert!(
        timeout(Duration::from_millis(20), receiver.recv_from(&mut buffer))
            .await
            .is_err()
    );
    target.clear().expect("clear");
    assert!(matches!(
        sink.send(HostTime(42), &[]),
        Err(BridgeError::NoTarget)
    ));
    target
        .update(
            receiver.local_addr().expect("address"),
            &AddressPolicy::loopback(),
            Duration::ZERO,
        )
        .expect("expire");
    assert!(target.current().expect("target").is_none());
    let second = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .await
        .expect("second receiver");
    target
        .update(
            second.local_addr().expect("address"),
            &AddressPolicy::loopback(),
            Duration::from_secs(5),
        )
        .expect("target");
    let mut second_sink =
        OscTrackerSink::bind_pcvr(false, target, OutputConfig::default()).expect("sink");
    second_sink
        .send(HostTime(42), &[tracker(TrackerRole::Hip)])
        .expect("new destination");
    timeout(Duration::from_secs(2), second.recv_from(&mut buffer))
        .await
        .expect("timeout")
        .expect("recv");
}

#[test]
fn host_info_shape_and_address_policy() {
    let policy = AddressPolicy::loopback();
    let value = br#"{"NAME":"VRChat-test","OSC_IP":"127.0.0.1","OSC_PORT":12345,"OSC_TRANSPORT":"UDP","EXTENSIONS":{}}"#;
    assert_eq!(
        parse_host_info(value, &policy)
            .expect("parse")
            .target(&policy)
            .expect("target"),
        SocketAddr::from((Ipv4Addr::LOCALHOST, 12345))
    );
    for value in [
        br#"{"NAME":"test","OSC_IP":"192.0.2.1","OSC_PORT":12345,"OSC_TRANSPORT":"UDP"}"#
            .as_slice(),
        br#"{"NAME":"test","OSC_IP":"example.com","OSC_PORT":12345,"OSC_TRANSPORT":"UDP"}"#,
        br#"{"NAME":"test","OSC_IP":"127.0.0.1","OSC_PORT":0,"OSC_TRANSPORT":"UDP"}"#,
        br#"{"NAME":"test","OSC_IP":"127.0.0.1","OSC_PORT":12345,"OSC_TRANSPORT":"TCP"}"#,
    ] {
        assert!(parse_host_info(value, &policy).is_err());
    }
    assert!(!policy.permits(SocketAddr::from(([192, 0, 2, 1], 9000))));
    assert!(AddressPolicy::approved_lan(vec![IpAddr::V4(Ipv4Addr::UNSPECIFIED)]).is_err());
    let tree = address_tree();
    for device in ["head", "leftwrist", "rightwrist"] {
        let node = &tree["CONTENTS"]["tracking"]["CONTENTS"]["vrsystem"]["CONTENTS"][device]["CONTENTS"]
            ["pose"];
        assert_eq!(node["TYPE"], "ffffff");
        assert_eq!(node["ACCESS"], 2);
        assert_eq!(
            node["FULL_PATH"],
            format!("/tracking/vrsystem/{device}/pose")
        );
        assert!(node.get("VALUE").is_none());
    }
}

async fn get(endpoint: SocketAddr, path: &str, host: &str, origin: Option<&str>) -> Vec<u8> {
    let mut stream = TcpStream::connect(endpoint).await.expect("connect");
    let origin = origin
        .map(|origin| format!("Origin: {origin}\r\n"))
        .unwrap_or_default();
    let request =
        format!("GET {path} HTTP/1.1\r\nHost: {host}\r\n{origin}Connection: close\r\n\r\n");
    stream.write_all(request.as_bytes()).await.expect("write");
    let mut result = Vec::new();
    timeout(Duration::from_secs(2), stream.read_to_end(&mut result))
        .await
        .expect("timeout")
        .expect("read");
    result
}

#[tokio::test]
async fn oscquery_real_http_metadata_tree_and_host_origin_checks() {
    let receiver = OscPoseReceiver::bind_loopback(0).await.expect("receiver");
    let service = OscQueryService::bind(ServiceConfig::loopback(
        receiver.local_addr().expect("address"),
    ))
    .await
    .expect("service");
    let endpoint = service.local_addr();
    let (stop, stopped) = oneshot::channel();
    let server = tokio::spawn(service.serve(async {
        let _ = stopped.await;
    }));
    let info = fetch_host_info(endpoint, endpoint.ip(), &AddressPolicy::loopback())
        .await
        .expect("HOST_INFO");
    assert_eq!(
        info.osc_port,
        receiver.local_addr().expect("address").port()
    );
    assert_eq!(info.osc_transport, "UDP");
    let bytes = get(endpoint, "/", &endpoint.to_string(), None).await;
    let split = bytes
        .windows(4)
        .position(|v| v == b"\r\n\r\n")
        .expect("header");
    let tree: serde_json::Value = serde_json::from_slice(&bytes[split + 4..]).expect("tree JSON");
    assert_eq!(tree, address_tree());
    let pose = get(
        endpoint,
        "/tracking/vrsystem/head/pose",
        &endpoint.to_string(),
        None,
    )
    .await;
    assert!(String::from_utf8_lossy(&pose).contains("ffffff"));
    assert!(
        get(endpoint, "/", "example.com", None)
            .await
            .starts_with(b"HTTP/1.1 403")
    );
    assert!(
        get(
            endpoint,
            "/",
            &endpoint.to_string(),
            Some("https://example.com")
        )
        .await
        .starts_with(b"HTTP/1.1 403")
    );
    stop.send(()).expect("stop");
    server.await.expect("server task").expect("serve");
}

#[test]
fn identity_rotation_is_valid() {
    let mut pose = tracker(TrackerRole::Hip);
    pose.pose.rotation = Quat::identity();
    assert!(encode_trackers(pose.time, &[pose], &OutputConfig::default()).is_ok());
}
