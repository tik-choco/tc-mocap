use mocap_link::{
    Action, Context, Delivery, DeviceLink, Error, Invite, MAX_FRAME, MAX_PLAINTEXT, PcAuthority,
    PcIdentity, PcLink, ResumeRecord, SignalingSecret, crypto,
};
use std::sync::Arc;

#[test]
fn pc_unreliable_waits_for_device_acceptance_confirmation() {
    let mut f = Fixture::new();
    f.pending();
    let accepted = send(f.pc.approve(NOW));
    assert_eq!(
        f.pc.seal(Delivery::Unreliable, b"too early", NOW),
        Err(Error::NotReady)
    );
    let data = f.pc.seal(Delivery::Reliable, b"safe", NOW).unwrap();
    assert!(matches!(
        f.dev.handle(&accepted, NOW)[0],
        Action::Accepted { .. }
    ));
    assert!(matches!(f.dev.handle(&data, NOW)[0], Action::Deliver(_)));
    let hello = f
        .dev
        .seal(Delivery::Reliable, b"device ready", NOW)
        .unwrap();
    assert!(matches!(f.pc.handle(&hello, NOW)[0], Action::Deliver(_)));
    let data = f.pc.seal(Delivery::Unreliable, b"now safe", NOW).unwrap();
    assert!(matches!(
        f.dev.handle_on(Delivery::Unreliable, &data, NOW)[0],
        Action::Deliver(_)
    ));
}

#[test]
fn concurrent_claims_consume_one_shared_invitation() {
    let f = Fixture::new();
    let mut links = Vec::new();
    for _ in 0..2 {
        let mut pc = PcLink::new(
            f.pc_key.clone(),
            f.authority.clone(),
            context(&f.invite),
            NOW,
        )
        .unwrap();
        let mut dev = DeviceLink::pair(
            identity(),
            f.invite.clone(),
            "device-example".into(),
            "".into(),
        )
        .unwrap();
        let server = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
        let finish = send(dev.handle(&server, NOW));
        links.push((pc, finish));
    }
    let claims: Vec<_> = links
        .into_iter()
        .map(|(mut pc, finish)| std::thread::spawn(move || pc.handle(&finish, NOW)))
        .collect();
    let results: Vec<_> = claims.into_iter().map(|t| t.join().unwrap()).collect();
    assert_eq!(
        results
            .iter()
            .filter(|actions| actions
                .iter()
                .any(|a| matches!(a, Action::PairingPending { .. })))
            .count(),
        1
    );
    assert_eq!(
        results
            .iter()
            .filter(|actions| closed(actions, Error::Authentication))
            .count(),
        1
    );
}

#[test]
fn malformed_points_and_signed_control_tampering_fail_closed() {
    let mut f = Fixture::new();
    let mut bad = f.invite.clone();
    bad.pc_public_key = [0; 65];
    bad.pc_public_key[0] = 4;
    assert!(bad.to_url("https://example.com/pwa").is_err());
    f.ready();
    let mut control = send(f.pc.close(NOW));
    control[4] ^= 1;
    assert!(closed(&f.dev.handle(&control, NOW), Error::Authentication));
}
const NOW: u64 = 1_800_000_000;
fn identity() -> Arc<PcIdentity> {
    Arc::new(PcIdentity::generate().unwrap().0)
}
fn send(actions: Vec<Action>) -> Vec<u8> {
    actions
        .into_iter()
        .find_map(|a| {
            if let Action::Send { bytes, .. } = a {
                Some(bytes)
            } else {
                None
            }
        })
        .expect("send")
}
fn closed(actions: &[Action], reason: Error) -> bool {
    actions
        .iter()
        .any(|a| matches!(a,Action::Closed{reason:r} if *r==reason))
}
fn context(invite: &Invite) -> Context {
    Context {
        room: invite.room.clone(),
        pc_peer_id: invite.pc_peer_id.clone(),
        device_peer_id: "device-example".into(),
    }
}
struct Fixture {
    pc_key: Arc<PcIdentity>,
    dev_key: Arc<PcIdentity>,
    authority: PcAuthority,
    invite: Invite,
    pc: PcLink,
    dev: DeviceLink,
}
impl Fixture {
    fn new() -> Self {
        let pc_key = identity();
        let dev_key = identity();
        let authority = PcAuthority::new();
        let invite = Invite::new(
            SignalingSecret::from_bytes([7; 32]),
            "pc-example".into(),
            pc_key.public_key(),
            NOW,
        )
        .unwrap();
        authority.open(invite.clone()).unwrap();
        let pc = PcLink::new(pc_key.clone(), authority.clone(), context(&invite), NOW).unwrap();
        let dev = DeviceLink::pair(
            dev_key.clone(),
            invite.clone(),
            "device-example".into(),
            "phone-a".into(),
        )
        .unwrap();
        Self {
            pc_key,
            dev_key,
            authority,
            invite,
            pc,
            dev,
        }
    }
    fn hello(&mut self) -> (Vec<u8>, Vec<u8>) {
        let ch = send(self.dev.start(NOW).unwrap());
        let sh = send(self.pc.handle(&ch, NOW));
        (ch, sh)
    }
    fn pending(&mut self) {
        let (_, sh) = self.hello();
        let cf = send(self.dev.handle(&sh, NOW));
        let actions = self.pc.handle(&cf, NOW);
        let pc_sas = actions
            .iter()
            .find_map(|a| {
                if let Action::PairingPending { sas, .. } = a {
                    Some(sas.clone())
                } else {
                    None
                }
            })
            .unwrap();
        let actions = self.dev.handle(&send(actions), NOW);
        assert!(
            actions
                .iter()
                .any(|a| matches!(a,Action::PairingPending{sas,..} if sas==&pc_sas))
        );
        assert_eq!(
            self.pc.seal(Delivery::Reliable, b"no", NOW),
            Err(Error::NotReady)
        );
        assert_eq!(
            self.dev.seal(Delivery::Reliable, b"no", NOW),
            Err(Error::NotReady)
        );
    }
    fn ready(&mut self) -> ResumeRecord {
        self.pending();
        let device = self.pc.pending_device().unwrap();
        assert_eq!(device.0, crypto::device_id(&self.dev_key.public_key()));
        let actions = self.dev.handle(&send(self.pc.approve(NOW)), NOW);
        actions
            .into_iter()
            .find_map(|a| {
                if let Action::Accepted { resume, .. } = a {
                    resume
                } else {
                    None
                }
            })
            .unwrap()
    }
}
#[test]
fn pair_resume_and_both_data_directions() {
    let mut f = Fixture::new();
    let record = f.ready();
    let data = f.dev.seal(Delivery::Reliable, b"c2s", NOW).unwrap();
    assert!(matches!(&f.pc.handle(&data,NOW)[0],Action::Deliver(b) if b==b"c2s"));
    let data = f.pc.seal(Delivery::Unreliable, b"s2c", NOW).unwrap();
    assert!(
        matches!(&f.dev.handle_on(Delivery::Unreliable,&data,NOW)[0],Action::Deliver(b) if b==b"s2c")
    );
    let mut pc = PcLink::new(
        f.pc_key.clone(),
        f.authority.clone(),
        context(&f.invite),
        NOW,
    )
    .unwrap();
    let mut dev =
        DeviceLink::resume(f.dev_key, record, "device-example".into(), "".into()).unwrap();
    let sh = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
    let cf = send(dev.handle(&sh, NOW));
    let accepted = send(pc.handle(&cf, NOW));
    assert!(matches!(
        dev.handle(&accepted, NOW)[0],
        Action::Accepted { .. }
    ));
    let data = dev.seal(Delivery::Reliable, b"resumed", NOW).unwrap();
    assert!(matches!(pc.handle(&data, NOW)[0], Action::Deliver(_)));
}
#[test]
fn wrong_pin_and_tampered_server_hello() {
    for pin in [true, false] {
        let mut f = Fixture::new();
        if pin {
            f.dev = DeviceLink::pair(
                f.dev_key.clone(),
                Invite::new(
                    SignalingSecret::from_bytes([7; 32]),
                    "pc-example".into(),
                    identity().public_key(),
                    NOW,
                )
                .unwrap(),
                "device-example".into(),
                "".into(),
            )
            .unwrap();
        }
        let (_, mut sh) = f.hello();
        if !pin {
            sh[80] ^= 1;
        }
        assert!(closed(&f.dev.handle(&sh, NOW), Error::Authentication));
    }
}
#[test]
fn client_signature_and_mac_tampering() {
    for index in [3, 98] {
        let mut f = Fixture::new();
        let (_, sh) = f.hello();
        let mut cf = send(f.dev.handle(&sh, NOW));
        cf[index] ^= 1;
        assert!(closed(&f.pc.handle(&cf, NOW), Error::Authentication));
        assert!(f.authority.approved().unwrap().is_empty());
    }
}
#[test]
fn expired_and_reused_invite() {
    let mut f = Fixture::new();
    let url = f.invite.to_url("https://example.com/pwa").unwrap();
    assert!(matches!(
        Invite::parse(&url, NOW + 120),
        Err(Error::Expired)
    ));
    f.ready();
    let mut pc = PcLink::new(f.pc_key, f.authority, context(&f.invite), NOW).unwrap();
    let mut dev =
        DeviceLink::pair(identity(), f.invite, "device-example".into(), "".into()).unwrap();
    let sh = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
    let cf = send(dev.handle(&sh, NOW));
    assert!(closed(&pc.handle(&cf, NOW), Error::Authentication));
}
#[test]
fn wrong_token_exhausts_shared_attempt_budget() {
    let f = Fixture::new();
    let wrong = Invite::new(
        SignalingSecret::from_bytes([7; 32]),
        "pc-example".into(),
        f.pc_key.public_key(),
        NOW,
    )
    .unwrap();
    for _ in 0..5 {
        let mut pc = PcLink::new(
            f.pc_key.clone(),
            f.authority.clone(),
            context(&f.invite),
            NOW,
        )
        .unwrap();
        let mut dev = DeviceLink::pair(
            identity(),
            wrong.clone(),
            "device-example".into(),
            "".into(),
        )
        .unwrap();
        let sh = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
        let cf = send(dev.handle(&sh, NOW));
        assert!(closed(&pc.handle(&cf, NOW), Error::Authentication));
    }
    let mut pc = PcLink::new(f.pc_key, f.authority, context(&f.invite), NOW).unwrap();
    let mut dev =
        DeviceLink::pair(f.dev_key, f.invite, "device-example".into(), "".into()).unwrap();
    let sh = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
    let cf = send(dev.handle(&sh, NOW));
    assert!(closed(&pc.handle(&cf, NOW), Error::Authentication));
}
#[test]
fn revoke_blocks_existing_and_resumed_sessions() {
    let mut f = Fixture::new();
    let record = f.ready();
    let id = crypto::device_id(&f.dev_key.public_key());
    f.authority.revoke(id).unwrap();
    assert!(closed(&f.pc.tick(NOW), Error::Revoked));
    let mut pc = PcLink::new(f.pc_key, f.authority, context(&f.invite), NOW).unwrap();
    let mut dev =
        DeviceLink::resume(f.dev_key, record, "device-example".into(), "".into()).unwrap();
    assert!(closed(
        &pc.handle(&send(dev.start(NOW).unwrap()), NOW),
        Error::Authentication
    ));
}
#[test]
fn replayed_hello_or_finish_cannot_authenticate() {
    let mut f = Fixture::new();
    let (ch, sh) = f.hello();
    let cf = send(f.dev.handle(&sh, NOW));
    assert!(closed(&f.pc.handle(&ch, NOW), Error::Invalid));
    let mut pc = PcLink::new(f.pc_key, f.authority, context(&f.invite), NOW).unwrap();
    let _ = pc.handle(&ch, NOW);
    assert!(closed(&pc.handle(&cf, NOW), Error::Authentication));
}
#[test]
fn application_payloads_pass_unchanged_and_ordering_belongs_to_protocol() {
    let mut f = Fixture::new();
    f.ready();
    for delivery in [Delivery::Reliable, Delivery::Unreliable] {
        let payload = b"synthetic envelope";
        let frame = f.dev.seal(delivery, payload, NOW).unwrap();
        assert_eq!(frame, payload);
        for _ in 0..2 {
            assert!(
                matches!(&f.pc.handle_on(delivery,&frame,NOW)[0],Action::Deliver(b) if b==payload)
            );
        }
    }
}
#[test]
fn strict_size_garbage_truncation_and_delivery() {
    for bytes in [vec![], vec![1], vec![1, 2, 0], vec![0; MAX_FRAME + 1]] {
        let mut f = Fixture::new();
        let result = f.pc.handle(&bytes, NOW);
        assert!(result.iter().any(|a| matches!(a, Action::Closed { .. })));
    }
    let mut f = Fixture::new();
    let (ch, _) = f.hello();
    assert!(closed(&f.dev.handle(&ch[..12], NOW), Error::Invalid));
    let mut f = Fixture::new();
    f.ready();
    assert_eq!(
        f.dev
            .seal(Delivery::Reliable, &vec![0; MAX_PLAINTEXT + 1], NOW),
        Err(Error::TooLarge)
    );
    let bytes = f
        .dev
        .seal(Delivery::Reliable, &vec![8; MAX_PLAINTEXT], NOW)
        .unwrap();
    assert_eq!(bytes.len(), MAX_FRAME);
    assert!(matches!(f.pc.handle(&bytes, NOW)[0], Action::Deliver(_)));
    assert_eq!(
        f.dev.seal(Delivery::Reliable, &[0, 1, 2], NOW),
        Err(Error::Invalid)
    );
    assert_eq!(
        f.dev.seal(Delivery::Reliable, &[], NOW),
        Err(Error::Invalid)
    );
}
#[test]
fn unknown_delivery_accepts_exact_application_payloads() {
    let mut f = Fixture::new();
    f.ready();
    // The wire payload contains no application record header or delivery byte.
    let bytes = f.dev.seal(Delivery::Unreliable, b"obs", NOW).unwrap();
    assert!(matches!(f.pc.handle(&bytes, NOW)[0], Action::Deliver(_)));
    let bytes = f.dev.seal(Delivery::Reliable, b"ctl", NOW).unwrap();
    assert!(matches!(f.pc.handle(&bytes, NOW)[0], Action::Deliver(_)));
}
#[test]
fn rejection_deadlines_backward_time_and_close() {
    let mut f = Fixture::new();
    f.pending();
    let bytes = send(f.pc.reject(NOW));
    assert!(closed(&f.dev.handle(&bytes, NOW), Error::Rejected));
    let mut f = Fixture::new();
    f.pending();
    assert!(closed(&f.pc.tick(NOW + 120), Error::Expired));
    let mut f = Fixture::new();
    f.ready();
    assert!(closed(&f.pc.tick(NOW - 1), Error::Expired));
    let mut f = Fixture::new();
    f.ready();
    assert!(closed(
        &f.dev.handle(&send(f.pc.close(NOW)), NOW),
        Error::Closed
    ));
    let mut f = Fixture::new();
    assert!(closed(&f.pc.tick(NOW + 10), Error::Expired));
    let mut f = Fixture::new();
    f.ready();
    assert_eq!(
        f.pc.seal(Delivery::Reliable, b"x", NOW + 3600),
        Err(Error::Expired)
    );
}
#[test]
fn invite_strict_validation() {
    let f = Fixture::new();
    let url = f.invite.to_url("https://example.com/pwa").unwrap();
    assert_eq!(
        Invite::parse(&url, NOW)
            .unwrap()
            .to_url("https://example.com/pwa")
            .unwrap(),
        url
    );
    for bad in [
        url.replace("#v=2", "#v=1"),
        format!("{url}&v=1"),
        url.replace("p=pc-example", "p=%70c-example"),
        url.replace("https:", "http:"),
        url.replace("example.com", "person@example.com"),
        url.replace("example.com", "例.example"),
        url.replace("&e=1800000120", "&e=01800000120"),
    ] {
        assert!(Invite::parse(&bad, NOW).is_err());
    }
    assert!(!format!("{:?}", f.invite).contains("t="));
}
#[test]
fn pkcs8_store_roundtrip_and_failure() {
    struct Store(Option<Vec<u8>>, bool);
    impl mocap_link::ByteStore for Store {
        fn load(&mut self) -> Result<Option<Vec<u8>>, Error> {
            Ok(self.0.clone())
        }
        fn save(&mut self, b: &[u8]) -> Result<(), Error> {
            if self.1 {
                return Err(Error::Store);
            }
            self.0 = Some(b.to_vec());
            Ok(())
        }
    }
    let mut store = Store(None, false);
    let key = PcIdentity::load_or_create(&mut store).unwrap();
    assert_eq!(
        key.public_key(),
        PcIdentity::load_or_create(&mut store).unwrap().public_key()
    );
    assert!(matches!(
        PcIdentity::load_or_create(&mut Store(None, true)),
        Err(Error::Store)
    ));
    assert!(PcIdentity::from_pkcs8(&[0; 20]).is_err());
}

#[test]
fn rotation_requires_approval_signature_and_updates_resume_credential() {
    let mut f = Fixture::new();
    let next = SignalingSecret::from_bytes([42; 32]);
    assert_eq!(f.pc.rotate(&next, NOW), Err(Error::NotReady));
    f.ready();
    let control = f.pc.rotate(&next, NOW).unwrap();
    assert_eq!(&control[..3], &[0, 0x23, 2]);
    let actions = f.dev.handle(&control, NOW);
    let Action::SignalingSecretRotated { resume } = &actions[0] else {
        panic!("rotation");
    };
    assert_eq!(resume.secret().unwrap(), next);
    assert_eq!(resume.room, next.room_id().unwrap());
    assert!(resume.validate(&f.dev_key.public_key()).is_ok());
    assert!(closed(&f.dev.handle(&control, NOW), Error::Invalid));
    let mut f = Fixture::new();
    f.ready();
    let mut forged = f.pc.rotate(&next, NOW).unwrap();
    forged[3] ^= 1;
    assert!(closed(&f.dev.handle(&forged, NOW), Error::Authentication));
}
#[test]
fn pending_pairing_never_delivers_plain_application_data() {
    let mut f = Fixture::new();
    f.pending();
    assert!(closed(&f.pc.handle(b"undeliverable", NOW), Error::NotReady));
    let mut f = Fixture::new();
    f.pending();
    assert!(closed(
        &f.dev.handle(b"undeliverable", NOW),
        Error::NotReady
    ));
}
#[test]
fn rotation_stops_device_application_traffic_until_resume() {
    let mut f = Fixture::new();
    f.ready();
    let next = SignalingSecret::from_bytes([42; 32]);
    let control = f.pc.rotate(&next, NOW).unwrap();
    let mut actions = f.dev.handle(&control, NOW);
    let Action::SignalingSecretRotated { resume } = actions.remove(0) else {
        panic!("rotation");
    };
    assert_eq!(
        f.dev.seal(Delivery::Reliable, b"stopped", NOW),
        Err(Error::NotReady)
    );
    let received = f.dev.handle(b"stopped", NOW);
    assert!(
        !received
            .iter()
            .any(|action| matches!(action, Action::Deliver(_)))
    );
    assert!(closed(&received, Error::NotReady));

    let context = Context {
        room: resume.room.clone(),
        pc_peer_id: resume.pc_peer_id.clone(),
        device_peer_id: "device-example".into(),
    };
    let mut pc = PcLink::new(f.pc_key, f.authority, context, NOW).unwrap();
    let mut dev =
        DeviceLink::resume(f.dev_key, resume, "device-example".into(), "".into()).unwrap();
    let server = send(pc.handle(&send(dev.start(NOW).unwrap()), NOW));
    let finish = send(dev.handle(&server, NOW));
    let accepted = send(pc.handle(&finish, NOW));
    assert!(matches!(
        dev.handle(&accepted, NOW)[0],
        Action::Accepted { .. }
    ));
    let frame = dev.seal(Delivery::Reliable, b"resumed", NOW).unwrap();
    assert!(matches!(&pc.handle(&frame, NOW)[0], Action::Deliver(bytes) if bytes == b"resumed"));
    let frame = pc.seal(Delivery::Reliable, b"reply", NOW).unwrap();
    assert!(matches!(&dev.handle(&frame, NOW)[0], Action::Deliver(bytes) if bytes == b"reply"));
}
#[test]
fn resume_record_rejects_legacy_and_mismatched_private_credential() {
    let mut f = Fixture::new();
    let mut record = f.ready();
    assert!(!format!("{record:?}").contains(&record.signaling_secret));
    record.version = 1;
    assert!(record.validate(&f.dev_key.public_key()).is_err());
    record.version = 2;
    record.room = "A".repeat(22);
    assert!(record.validate(&f.dev_key.public_key()).is_err());
}
