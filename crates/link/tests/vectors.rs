use mocap_link::{Invite, ResumeRecord, SignalingSecret, crypto::*};
use serde_json::Value;
#[test]
fn all_shared_v2_vector_fields_match() {
    let v: Value =
        serde_json::from_str(include_str!("../../../specs/test-vectors/pairing-v2.json")).unwrap();
    let text = |key: &str| v[key].as_str().unwrap();
    let bytes = |key: &str| hex::decode(text(key)).unwrap();
    let fixed = |key: &str| -> [u8; 32] { bytes(key).try_into().unwrap() };
    assert_eq!(v["version"], 2);
    let secret = SignalingSecret::from_bytes(fixed("signalingSecret"));
    assert_eq!(secret.derive_psk().unwrap(), fixed("psk"));
    assert_eq!(secret.room_id().unwrap(), text("room"));
    let hello = bytes("clientHello");
    let server = bytes("serverUnsigned");
    assert_eq!(&hello[..4], &[0, 1, 2, 0]);
    assert_eq!(&hello[4..69], bytes("devicePublicKey"));
    assert_eq!(&hello[69..101], bytes("nonceC"));
    assert_eq!(&server[..3], &[0, 2, 2]);
    assert_eq!(&server[3..68], bytes("pcPublicKey"));
    assert_eq!(&server[68..], bytes("nonceS"));
    let th2 = transcript(
        text("room"),
        text("pcPeerId"),
        text("devicePeerId"),
        &hello,
        &server,
    );
    assert_eq!(th2, fixed("th2"));
    verify(&bytes("pcPublicKey"), &th2, &bytes("serverSignature")).unwrap();
    let th3 = hash(&[th2.as_slice(), &bytes("serverSignature")].concat());
    assert_eq!(th3, fixed("th3"));
    verify(&bytes("devicePublicKey"), &th3, &bytes("clientSignature")).unwrap();
    assert_eq!(pair_mac(&fixed("token"), &th3), fixed("pairMac"));
    assert_eq!(sas(&th3), text("sas"));
    assert_eq!(
        device_id(&bytes("devicePublicKey")).to_string(),
        text("deviceId")
    );
    for (name, kind, domain, body) in [
        (
            "pendingControl",
            0x20,
            b"tc-mocap status v2".as_slice(),
            vec![1],
        ),
        (
            "acceptedControl",
            0x20,
            b"tc-mocap status v2".as_slice(),
            vec![0],
        ),
        (
            "rejectedControl",
            0x20,
            b"tc-mocap status v2".as_slice(),
            vec![2],
        ),
        (
            "closeControl",
            0x22,
            b"tc-mocap close v2".as_slice(),
            vec![4],
        ),
        (
            "rotationControl",
            0x23,
            b"tc-mocap rotate v2".as_slice(),
            bytes("rotatedSignalingSecret"),
        ),
    ] {
        let control = bytes(name);
        assert_eq!(&control[..3], &[0, kind, 2]);
        assert_eq!(&control[3..3 + body.len()], body);
        verify(
            &bytes("pcPublicKey"),
            &control_hash(domain, &th3, &body),
            &control[3 + body.len()..],
        )
        .unwrap();
    }
    assert_eq!(
        routing_room(&fixed("rotatedSignalingSecret")).unwrap(),
        text("rotatedRoom")
    );
    let invite = Invite::parse(text("inviteUrl"), v["now"].as_u64().unwrap()).unwrap();
    assert_eq!(invite.signaling_secret, secret);
    assert_eq!(invite.room, text("room"));
    assert_eq!(
        invite.to_url("https://example.com/pwa").unwrap(),
        text("inviteUrl")
    );
    let record = ResumeRecord::new(
        &secret,
        invite.pc_peer_id.clone(),
        invite.pc_public_key,
        &bytes("devicePublicKey"),
    )
    .unwrap();
    assert!(record.validate(&bytes("devicePublicKey")).is_ok());
}
