#[path = "support/relay.rs"]
mod relay;
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use bytes::Bytes;
use mocap_link::SignalingSecret;
use mocap_transport_mistlib::{
    Delivery, MistlibConfig, MistlibError, MistlibNode, RawEvent, generate_room_id,
};
use std::process::{Child, Command, Stdio};
use std::time::Duration;

#[test]
fn relay_accepts_delayed_websocket_upgrade() {
    let relay = relay::Relay::start();
    let stream = std::net::TcpStream::connect(("127.0.0.1", relay.port)).unwrap();
    // Exceeds the relay's historical 25 ms timeout before the HTTP upgrade.
    std::thread::sleep(Duration::from_millis(100));
    let (mut socket, _) =
        tokio_tungstenite::tungstenite::client(format!("ws://127.0.0.1:{}", relay.port), stream)
            .expect("a scheduled client must be allowed to finish the WebSocket upgrade");
    socket.close(None).unwrap();
}

struct ChildGuard(Child);
impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

// Run this libtest executable as a second process to isolate mistlib's singleton.
#[tokio::test]
#[ignore = "subprocess helper; invoked automatically by offline_two_process_echo"]
async fn child_echo() {
    let Ok(port) = std::env::var("MOCAP_TEST_RELAY_PORT") else {
        return;
    };
    let room = std::env::var("MOCAP_TEST_ROOM").unwrap();
    let (mut node, mut events) = MistlibNode::start_loopback_test(
        MistlibConfig::default(),
        "tcm-pc-echo".into(),
        room,
        port.parse().unwrap(),
    )
    .unwrap();
    tokio::time::timeout(Duration::from_secs(45), async {
        let mut count = 0;
        while let Some(event) = events.recv().await {
            if let RawEvent::Message { peer_id, bytes, .. } = event {
                let delivery = if bytes == b"offline-unreliable"[..] {
                    Delivery::Unreliable
                } else {
                    Delivery::Reliable
                };
                node.send(&peer_id, delivery, bytes).await.unwrap();
                count += 1;
                if count == 2 {
                    return;
                }
            }
        }
        panic!("child: event channel closed before both application echoes");
    })
    .await
    .expect("child: no direct application record within 45 seconds");
    // Allow the WebRTC reliable queue to flush before teardown.
    tokio::time::sleep(Duration::from_millis(300)).await;
    node.shutdown().unwrap();
}

#[tokio::test]
async fn offline_two_process_echo() {
    let relay = relay::Relay::start();
    let room = generate_room_id().unwrap();
    let (mut node, mut events) = MistlibNode::start_loopback_test(
        MistlibConfig::default(),
        "tcm-pc-parent".into(),
        room.clone(),
        relay.port,
    )
    .unwrap();
    assert!(matches!(
        MistlibNode::start_loopback_test(
            MistlibConfig::default(),
            "tcm-pc-second".into(),
            room.clone(),
            relay.port,
        ),
        Err(MistlibError::AlreadyRunning)
    ));
    assert_eq!(
        node.send("not-connected", Delivery::Reliable, Bytes::new())
            .await,
        Err(MistlibError::UnknownPeer)
    );
    assert_eq!(
        node.send("", Delivery::Reliable, Bytes::new()).await,
        Err(MistlibError::InvalidId)
    );
    assert_eq!(
        node.send("peer", Delivery::Reliable, Bytes::from(vec![0; 65537]))
            .await,
        Err(MistlibError::TooLarge)
    );
    let mut child = ChildGuard(
        Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "child_echo", "--ignored", "--nocapture"])
            .env("MOCAP_TEST_RELAY_PORT", relay.port.to_string())
            .env("MOCAP_TEST_ROOM", &room)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap(),
    );
    let result = tokio::time::timeout(Duration::from_secs(35), async {
        let mut sent = false;
        let mut reliable_echoed = false;
        while let Some(event) = events.recv().await {
            match event {
                RawEvent::PeerConnected { peer_id } if peer_id == "tcm-pc-echo" && !sent => {
                    node.send(
                        &peer_id,
                        Delivery::Reliable,
                        Bytes::from_static(b"offline-echo"),
                    )
                    .await
                    .unwrap();
                    sent = true;
                }
                RawEvent::Message {
                    peer_id,
                    delivery,
                    bytes,
                } => {
                    assert_eq!(peer_id, "tcm-pc-echo");
                    assert_eq!(delivery, None);
                    if !reliable_echoed {
                        assert_eq!(&bytes[..], b"offline-echo");
                        reliable_echoed = true;
                        node.send(
                            &peer_id,
                            Delivery::Unreliable,
                            Bytes::from_static(b"offline-unreliable"),
                        )
                        .await
                        .unwrap();
                    } else {
                        assert_eq!(&bytes[..], b"offline-unreliable");
                        return;
                    }
                }
                RawEvent::Signaling {
                    state: mocap_transport_mistlib::SignalingState::PeerConnectionTimeout,
                } => {
                    panic!(
                        "parent: direct connection timed out; child status: {:?}",
                        child.0.try_wait().unwrap()
                    );
                }
                _ => {}
            }
        }
        panic!("parent: event channel closed before echo");
    })
    .await;
    node.shutdown().unwrap();
    result.expect("offline WebSocket signaling succeeded locally but no host-candidate WebRTC echo within 35 seconds");
    // Restart after teardown with a fresh room and verify actual room construction.
    let (mut restarted, mut events) = MistlibNode::start_loopback_test(
        MistlibConfig::default(),
        "tcm-pc-restart".into(),
        generate_room_id().unwrap(),
        relay.port,
    )
    .unwrap();
    assert!(matches!(
        events.recv().await,
        Some(RawEvent::Signaling { .. })
    ));
    restarted.shutdown().unwrap();
    let status = child.0.wait().unwrap();
    assert!(status.success(), "echo child failed");
}

#[tokio::test]
#[ignore = "requires public Nostr relays and a manually started echo example"]
async fn public_nostr_echo() {
    let room = std::env::var("MOCAP_NOSTR_TEST_ROOM").expect("set a dedicated test room");
    let peer = std::env::var("MOCAP_NOSTR_TEST_PEER").expect("set echo peer id");
    let secret = SignalingSecret::from_bytes(
        URL_SAFE_NO_PAD
            .decode(std::env::var("MOCAP_NOSTR_TEST_SECRET").expect("set a private test secret"))
            .unwrap()
            .try_into()
            .unwrap(),
    );
    assert_eq!(secret.room_id().unwrap(), room);
    let (mut node, mut events) = MistlibNode::start(
        MistlibConfig::default()
            .with_signaling_secret(&secret)
            .unwrap(),
        "tcm-pc-manual".into(),
        room,
    )
    .unwrap();
    tokio::time::timeout(Duration::from_secs(60), async {
        while let Some(event) = events.recv().await {
            match event {
                RawEvent::PeerConnected { peer_id } if peer_id == peer => {
                    node.send(
                        &peer,
                        Delivery::Reliable,
                        Bytes::from_static(b"manual-echo"),
                    )
                    .await
                    .unwrap();
                }
                RawEvent::Message { peer_id, bytes, .. }
                    if peer_id == peer && bytes == b"manual-echo"[..] =>
                {
                    return;
                }
                _ => {}
            }
        }
        panic!("public Nostr transport closed before echo");
    })
    .await
    .unwrap();
    node.shutdown().unwrap();
}
