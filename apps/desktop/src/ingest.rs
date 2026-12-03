//! Authenticated session guards and locally initiated clock exchanges.
use crate::{
    Config,
    engine::{Action, Control, Input},
};
use bytes::Bytes;
use mocap_calibration::profile::FocusCondition;
use mocap_core::*;
use mocap_privacy_policy::{AddressClass, classify};
use mocap_protocol::{
    self as protocol, RateGuard, SequenceGuard, TimeJumpGuard, ValidatedMessage, pb,
};
use mocap_time_sync::{
    ClockQuality, FourTimestampSample, FrameTimeEstimator, FrameTimestamp, TimeSyncEstimator,
};
use mocap_transport::{
    Delivery, PathInfo, PeerHandle, PeerIdentity, TransportAdapter, TransportEvent,
};
use mocap_transport_mistlib::LinkedTransport;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{Arc, RwLock},
    time::{Duration, Instant},
};
use tokio::sync::mpsc;

struct Peer {
    identity: PeerIdentity,
    // Host-local epoch prevents queued samples surviving an authenticated resume.
    session: SessionId,
    // The device chooses a new wire session for each authenticated connection.
    wire_session: Option<u64>,
    path: PathInfo,
    hello: bool,
    rate: RateGuard,
    sequences: SequenceGuard,
    calibration_sequences: SequenceGuard,
    calibration_jumps: BTreeMap<(u32, u32, u64), TimeJumpGuard>,
    jumps: BTreeMap<(u32, u32, u64), TimeJumpGuard>,
    sync: TimeSyncEstimator,
    pending: BTreeMap<u32, HostTime>,
    cameras: BTreeMap<u32, pb::CameraDescriptor>,
    last_sync: Instant,
    created: Instant,
    readiness: BTreeMap<u32, (u32, ClockId, bool)>,
    clocks: BTreeSet<ClockId>,
    clock_updates: BTreeMap<u32, HostTime>,
}
/// Record unsupported locks without rejecting otherwise valid observations.
fn camera_constraints(descriptor: &pb::CameraDescriptor) -> Vec<&'static str> {
    [
        (!descriptor.focus_locked, "focus_unlocked"),
        (!descriptor.exposure_locked, "exposure_unlocked"),
        (!descriptor.white_balance_locked, "white_balance_unlocked"),
    ]
    .into_iter()
    .filter_map(|(unlocked, name)| unlocked.then_some(name))
    .collect()
}

/// The wire flag confirms a focus mode, not a manual distance or setting ID.
fn focus_matches(condition: &FocusCondition, locked: bool) -> bool {
    match condition {
        FocusCondition::Manual { .. } | FocusCondition::Locked { .. } => locked,
        FocusCondition::Auto => !locked,
        FocusCondition::Unknown => false,
    }
}

fn descriptor_matches(
    descriptor: &pb::CameraDescriptor,
    frame: &protocol::ValidatedPose2DFrame,
    focus: Option<&FocusCondition>,
) -> bool {
    descriptor.camera_epoch == frame.camera_epoch
        && descriptor.width == frame.image_size.width
        && descriptor.height == frame.image_size.height
        && descriptor.intrinsics_revision == frame.intrinsics_revision
        && descriptor.orientation == frame.orientation as i32
        && focus.is_none_or(|condition| focus_matches(condition, descriptor.focus_locked))
}

fn peer_status(peer: &Peer, label: &str) -> serde_json::Value {
    serde_json::json!({"device_id":peer.identity.device.0.to_string(),"label":label,
        "path":if peer.path.remote.is_some(){"direct"}else{"unknown"},
        "cameras":peer.cameras.values().map(|d|serde_json::json!({"key":format!("{}:{}",peer.identity.device.0,d.camera_index),"constraints":camera_constraints(d)})).collect::<Vec<_>>()})
}
fn path_allowed(path: &PathInfo) -> bool {
    // mistlib exposes no selected ICE endpoint; its configured host-only policy is
    // enforced below the authenticated link. Never invent observed path evidence.
    !path.relayed
        && path.remote.is_none_or(|remote| {
            matches!(
                classify(remote.ip()),
                AddressClass::PrivateLan | AddressClass::UniqueLocalV6 | AddressClass::LinkLocal
            )
        })
}
/// Drain only transport-authenticated sessions; an unknown handle is never decoded.
pub(crate) async fn run(
    config: Config,
    transport: Arc<LinkedTransport>,
    mut events: mpsc::Receiver<TransportEvent>,
    control: Control,
    peers_status: Arc<RwLock<serde_json::Value>>,
) {
    let mut peers = BTreeMap::<PeerHandle, Peer>::new();
    let mut round = 0_u32;
    let mut next_session = 0_u64;
    let mut tick = tokio::time::interval(Duration::from_millis(200));
    loop {
        tokio::select! {
            _=tick.tick()=> {
                if control.stop.load(std::sync::atomic::Ordering::Acquire) {break;}
                for (handle,peer) in &mut peers {
                    let frequency=if peer.created.elapsed()<Duration::from_secs(12){Duration::from_millis(200)}else{Duration::from_secs(1)};
                    if peer.last_sync.elapsed()<frequency {continue;}
                    peer.last_sync=Instant::now();round=round.wrapping_add(1);let t1=HostClock::now();
                    peer.pending.retain(|_,t|t1.secs_since(*t)<3.0);
                    let wire=pb::Envelope {protocol_version:1,body:Some(pb::envelope::Body::TimeSync(pb::TimeSync {round_id:round,host_send_ns:t1.0,..Default::default()}))};
                    if let Ok(bytes)=protocol::encode_envelope(&wire) && transport.send(*handle,Delivery::Reliable,Bytes::from(bytes)).is_ok() {peer.pending.insert(round,t1);}
                    // Clock ageing withdraws fusion admission even when no new frames arrive.
                    for (index,(epoch,clock,locked)) in &mut peer.readiness {
                        if *locked && peer.sync.estimate(*clock,t1).quality!=ClockQuality::Locked
                            && control.notify(Action::CameraReady(CameraKey {device:peer.identity.device,index:*index},peer.session,CameraEpoch(*epoch),*clock,false)) {*locked=false;}
                    }
                }
            }
            event=events.recv()=> {
                let Some(event)=event else {break};
                match event {
                    TransportEvent::Connected {peer,identity,path}=> {
                        if !path_allowed(&path) || identity.device==DeviceId::LOCAL || identity.key_fingerprint.len()!=64 {transport.close(peer,"authorization rejected");continue;}
                        next_session = match next_session.checked_add(1) {Some(epoch) => epoch, None => {transport.close(peer,"session exhausted");continue;}};
                        peers.insert(peer,Peer {identity,session:SessionId(next_session),wire_session:None,path,hello:false,rate:RateGuard::default(),sequences:SequenceGuard::default(),calibration_sequences:SequenceGuard::default(),calibration_jumps:BTreeMap::new(),jumps:BTreeMap::new(),sync:TimeSyncEstimator::default(),pending:BTreeMap::new(),cameras:BTreeMap::new(),readiness:BTreeMap::new(),clocks:BTreeSet::new(),clock_updates:BTreeMap::new(),last_sync:Instant::now()-Duration::from_secs(1),created:Instant::now()});
                    }
                    TransportEvent::PathChanged {peer,path}=> {
                        if let Some(p)=peers.get_mut(&peer) {
                            if !path_allowed(&path) {transport.close(peer,"path rejected");for index in p.cameras.keys(){control.notify(Action::CameraLost(CameraKey {device:p.identity.device,index:*index}));}peers.remove(&peer);}
                            else {p.path=path;}
                        } else {transport.close(peer,"unknown peer");}
                    }
                    TransportEvent::Disconnected {peer,..}=> if let Some(p)=peers.remove(&peer) {for index in p.cameras.keys(){control.notify(Action::CameraLost(CameraKey {device:p.identity.device,index:*index}));}},
                    TransportEvent::Message {peer,payload,..}=> {
                        let Some(p)=peers.get_mut(&peer) else {transport.close(peer,"unknown peer");continue};
                        if process(peer,p,&payload,&control,&config).is_err() {transport.close(peer,"invalid device message");for index in p.cameras.keys(){control.notify(Action::CameraLost(CameraKey {device:p.identity.device,index:*index}));}peers.remove(&peer);}
                    }
                }
                let devices=transport.pairing_state(crate::link::now()).map(|s|s.devices).unwrap_or_default();
                let status=serde_json::json!(peers.values().map(|peer|{let id=peer.identity.device.0.to_string();let label=devices.iter().find(|d|d.device_id==id).map_or("paired device",|d|d.label.as_str());peer_status(peer,label)}).collect::<Vec<_>>());
                if let Ok(mut current)=peers_status.write(){*current=status;}
            }
        }
    }
    for peer in peers.values() {
        for index in peer.cameras.keys() {
            control.notify(Action::CameraLost(CameraKey {
                device: peer.identity.device,
                index: *index,
            }));
        }
    }
    if let Ok(mut current) = peers_status.write() {
        *current = serde_json::json!([]);
    }
}
fn process(
    _handle: PeerHandle,
    p: &mut Peer,
    payload: &[u8],
    control: &Control,
    config: &Config,
) -> std::result::Result<(), ()> {
    let now = HostClock::now();
    p.rate.check(now).map_err(|_| ())?;
    let wire = protocol::decode_envelope(payload).map_err(|_| ())?;
    let size = match wire.body.as_ref() {
        Some(pb::envelope::Body::CalibrationObservation(c)) => {
            p.cameras.get(&c.camera_index).map(|d| ImageSize {
                width: d.width,
                height: d.height,
            })
        }
        _ => None,
    };
    let message = protocol::validate_envelope(&wire, size).map_err(|_| ())?;
    match message {
        ValidatedMessage::Hello(hello) => {
            let hello = hello.as_pb();
            if p.hello
                || hello.device_id != p.identity.device.0
                || hello.session_id == 0
                || hello.mode != pb::ProcessingMode::KeypointsOnly as i32
            {
                return Err(());
            }
            p.wire_session = Some(hello.session_id);
            p.hello = true;
        }
        ValidatedMessage::TimeSync(reply) => {
            let reply = reply.as_pb();
            let sent = p.pending.remove(&reply.round_id).ok_or(())?;
            if sent.0 != reply.host_send_ns || reply.device_clock_id == 0 {
                return Err(());
            }
            let clock = ClockId(reply.device_clock_id);
            if p.clocks.len() >= 2 && !p.clocks.contains(&clock) {
                return Err(());
            }
            p.clocks.insert(clock);
            if p.sync
                .observe(FourTimestampSample {
                    clock: ClockId(reply.device_clock_id),
                    t1: sent,
                    t2_ns: reply.device_receive_ns,
                    t3_ns: reply.device_send_ns,
                    t4: now,
                })
                .map_err(|_| ())?
                .event
                .is_some()
            {
                for index in p.cameras.keys() {
                    control.notify(Action::CameraLost(CameraKey {
                        device: p.identity.device,
                        index: *index,
                    }));
                }
            }
        }
        ValidatedMessage::CameraDescriptor(descriptor) => {
            if !p.hello {
                return Err(());
            }
            let d = descriptor.into_pb();
            if p.cameras.len() >= 32 && !p.cameras.contains_key(&d.camera_index) {
                return Err(());
            }
            if p.cameras
                .get(&d.camera_index)
                .is_some_and(|old| d.camera_epoch < old.camera_epoch)
            {
                return Err(());
            }
            let key = CameraKey {
                device: p.identity.device,
                index: d.camera_index,
            };
            let configuration = config
                .camera_configurations
                .iter()
                .find(|c| c.camera == key)
                .cloned()
                .unwrap_or_else(|| {
                    crate::engine::calib::configuration(
                        key,
                        ImageSize {
                            width: d.width,
                            height: d.height,
                        },
                        &d.facing,
                        d.focus_locked,
                    )
                });
            if !control.notify(Action::CameraConfiguration(configuration))
                || !control.notify(Action::CameraReady(
                    key,
                    p.session,
                    CameraEpoch(d.camera_epoch),
                    ClockId(0),
                    false,
                ))
            {
                return Err(());
            }
            p.cameras.insert(d.camera_index, d);
        }
        ValidatedMessage::Pose2DFrame(frame) => {
            if !p.hello || Some(frame.session_id) != p.wire_session {
                return Err(());
            }
            let descriptor = p.cameras.get(&frame.camera_index).ok_or(())?;
            let key = CameraKey {
                device: p.identity.device,
                index: frame.camera_index,
            };
            let focus = config
                .camera_configurations
                .iter()
                .find(|c| c.camera == key)
                .map(|c| &c.focus);
            if !descriptor_matches(descriptor, &frame, focus) {
                control.notify(Action::CameraInvalid(key));
                return Ok(());
            }
            if p.sequences
                .check(frame.camera_index, frame.camera_epoch, frame.sequence)
                .is_err()
            {
                return Ok(());
            }
            let jump_key = (
                frame.camera_index,
                frame.camera_epoch,
                frame.source_clock_id,
            );
            if p.jumps.len() >= 32 && !p.jumps.contains_key(&jump_key) {
                return Err(());
            }
            p.jumps
                .entry(jump_key)
                .or_default()
                .check(frame.frame_timestamp_ns)
                .map_err(|_| ())?;
            let clock = ClockId(frame.source_clock_id);
            let estimate = p.sync.estimate(clock, now);
            if let Some(mapping) = estimate.mapping
                && p.clock_updates.get(&frame.camera_index) != Some(&mapping.updated_at)
                && control.notify(Action::ClockStatus(key, Some(mapping.uncertainty_ns)))
            {
                p.clock_updates
                    .insert(frame.camera_index, mapping.updated_at);
            }
            let locked = estimate.quality == ClockQuality::Locked;
            let ready = (frame.camera_epoch, clock, locked);
            if p.readiness.get(&frame.camera_index) != Some(&ready)
                && control.notify(Action::CameraReady(
                    key,
                    p.session,
                    CameraEpoch(frame.camera_epoch),
                    clock,
                    locked,
                ))
            {
                p.readiness.insert(frame.camera_index, ready);
            }
            if !locked {
                return Ok(());
            }
            let time = FrameTimeEstimator::default()
                .estimate(
                    FrameTimestamp {
                        clock,
                        timestamp_ns: frame.frame_timestamp_ns,
                        kind: frame.timestamp_kind,
                        uncertainty_ns: frame.timestamp_uncertainty_us as f64 * 1000.0,
                    },
                    now,
                    estimate.mapping.as_ref(),
                    None,
                )
                .map_err(|_| ())?;
            if time.time.0 > now.0.saturating_add(time.uncertainty_ns)
                || now.secs_since(time.time) > 0.3
            {
                return Ok(());
            }
            let observation = Pose2DObservation {
                // Wire coordinates already refer to the unmirrored calibration image,
                // exactly like joints. Crop and orientation are metadata, not a second warp.
                details: frame.details,
                camera: key,
                epoch: CameraEpoch(frame.camera_epoch),
                sequence: frame.sequence,
                model_id: frame.model_id,
                intrinsics_revision: frame.intrinsics_revision,
                image_size: frame.image_size,
                frame_time: time.time,
                frame_time_uncertainty_ns: time.uncertainty_ns,
                timestamp_kind: time.timestamp_kind,
                received_at: now,
                joints: frame.joints,
            };
            let _ = control.input.try_send(Input::Observation(observation));
        }
        ValidatedMessage::Goodbye(_) => {
            for index in p.cameras.keys() {
                control.notify(Action::CameraLost(CameraKey {
                    device: p.identity.device,
                    index: *index,
                }));
            }
        }
        ValidatedMessage::Capabilities(_) | ValidatedMessage::Health(_) => {
            if !p.hello {
                return Err(());
            }
        }
        ValidatedMessage::CalibrationObservation(c) => {
            if !p.hello {
                return Err(());
            }
            let c = c.into_pb();
            let descriptor = p.cameras.get(&c.camera_index).ok_or(())?;
            if descriptor.camera_epoch != c.camera_epoch {
                return Err(());
            }
            if p.calibration_sequences
                .check(c.camera_index, c.camera_epoch, c.sequence)
                .is_err()
            {
                return Ok(());
            }
            let jump_key = (c.camera_index, c.camera_epoch, c.source_clock_id);
            if p.calibration_jumps.len() >= 32 && !p.calibration_jumps.contains_key(&jump_key) {
                return Err(());
            }
            p.calibration_jumps
                .entry(jump_key)
                .or_default()
                .check(c.frame_timestamp_ns)
                .map_err(|_| ())?;
            let estimate = p.sync.estimate(ClockId(c.source_clock_id), now);
            if estimate.quality != ClockQuality::Locked {
                return Ok(());
            }
            let mapping = estimate.mapping.ok_or(())?;
            let time = mapping.to_host(c.frame_timestamp_ns);
            if time.0 > now.0.saturating_add(mapping.uncertainty_ns as i64)
                || now.secs_since(time) > 0.3
            {
                return Ok(());
            }
            let _ = control
                .input
                .try_send(Input::Calibration(crate::engine::CalibrationCorners {
                    key: CameraKey {
                        device: p.identity.device,
                        index: c.camera_index,
                    },
                    time,
                    board_id: c.board_id,
                    corners: c
                        .corners
                        .into_iter()
                        .map(|c| (c.id, c.u as f64, c.v as f64))
                        .collect(),
                }));
        }
        // Host-to-device messages are never accepted from a device.
        ValidatedMessage::CalibrationControl(_) | ValidatedMessage::CalibrationFeedback(_) => {
            return Err(());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{
        atomic::{AtomicBool, AtomicU64},
        mpsc as std_mpsc,
    };

    fn fixture() -> (Peer, Control, std_mpsc::Receiver<Input>) {
        let (commands, _) = std_mpsc::sync_channel(32);
        let (input, rx) = std_mpsc::sync_channel(32);
        let control = Control {
            preview_requested: Arc::new(AtomicU64::new(0)),
            preview: Arc::new(RwLock::new(None)),
            commands,
            input,
            output: Arc::new(AtomicBool::new(true)),
            stop: Arc::new(AtomicBool::new(false)),
            ticks: Arc::new(AtomicU64::new(0)),
            snapshots: Arc::new(RwLock::new((serde_json::json!({}), serde_json::json!({})))),
            device_tx: Default::default(),
        };
        let peer = Peer {
            identity: PeerIdentity {
                device: DeviceId(1),
                key_fingerprint: "00".repeat(32),
            },
            session: SessionId(100),
            wire_session: None,
            path: PathInfo {
                local: None,
                remote: Some("192.168.1.2:8443".parse().unwrap()),
                relayed: false,
            },
            hello: false,
            rate: RateGuard::default(),
            sequences: SequenceGuard::default(),
            calibration_sequences: SequenceGuard::default(),
            calibration_jumps: BTreeMap::new(),
            jumps: BTreeMap::new(),
            sync: TimeSyncEstimator::default(),
            pending: BTreeMap::new(),
            cameras: BTreeMap::new(),
            readiness: BTreeMap::new(),
            clocks: BTreeSet::new(),
            clock_updates: BTreeMap::new(),
            last_sync: Instant::now(),
            created: Instant::now(),
        };
        (peer, control, rx)
    }
    fn bytes(frame: pb::Pose2DFrame) -> Vec<u8> {
        protocol::encode_envelope(&pb::Envelope {
            protocol_version: 1,
            body: Some(pb::envelope::Body::Pose2dFrame(frame)),
        })
        .unwrap()
    }
    fn hello_bytes(device_id: u64, session_id: u64) -> Vec<u8> {
        protocol::encode_envelope(&pb::Envelope {
            protocol_version: 1,
            body: Some(pb::envelope::Body::Hello(pb::Hello {
                min_protocol_version: 1,
                max_protocol_version: 1,
                device_id,
                session_id,
                mode: pb::ProcessingMode::KeypointsOnly as i32,
                app_version: "synthetic".into(),
            })),
        })
        .unwrap()
    }
    #[test]
    fn hello_records_full_width_wire_session_without_replacing_host_epoch() {
        let (mut peer, control, input) = fixture();
        let config = Config::default();
        let session = 18_446_744_073_709_551_613;
        for (device_id, session_id) in [(2, session), (1, 0)] {
            assert!(
                process(
                    PeerHandle(1),
                    &mut peer,
                    &hello_bytes(device_id, session_id),
                    &control,
                    &config
                )
                .is_err()
            );
            assert!(!peer.hello);
            assert!(peer.wire_session.is_none());
        }
        process(
            PeerHandle(1),
            &mut peer,
            &hello_bytes(1, session),
            &control,
            &config,
        )
        .unwrap();
        assert!(peer.hello);
        assert_eq!(peer.wire_session, Some(session));
        assert_eq!(peer.session, SessionId(100));
        for session_id in [session, session - 1] {
            assert!(
                process(
                    PeerHandle(1),
                    &mut peer,
                    &hello_bytes(1, session_id),
                    &control,
                    &config
                )
                .is_err()
            );
        }
        assert_eq!(peer.wire_session, Some(session));
        assert!(input.try_recv().is_err());
    }
    #[test]
    fn reconnected_peer_accepts_new_wire_session_and_rejects_previous_session() {
        let first_session = 18_446_744_073_709_551_613;
        let next_session = first_session - 2;
        let config = Config::default();
        let (mut previous, previous_control, _) = fixture();
        process(
            PeerHandle(1),
            &mut previous,
            &hello_bytes(1, first_session),
            &previous_control,
            &config,
        )
        .unwrap();
        // Connected builds fresh peer guards and advances only the host-local epoch.
        let (mut peer, control, input) = fixture();
        peer.session = SessionId(previous.session.0 + 1);
        process(
            PeerHandle(1),
            &mut peer,
            &hello_bytes(1, next_session),
            &control,
            &config,
        )
        .unwrap();
        let camera = mocap_synthetic_input::rig::ring(
            2,
            3.0,
            1.3,
            1.75,
            mocap_synthetic_input::rig::Resolution::Hd720,
        )
        .unwrap()
        .remove(0);
        let now = HostClock::now();
        let frame = crate::tests::frame(&camera, next_session, 1, now);
        peer.cameras.insert(
            frame.camera_index,
            pb::CameraDescriptor {
                camera_index: frame.camera_index,
                camera_epoch: frame.camera_epoch,
                width: frame.image_width,
                height: frame.image_height,
                orientation: frame.orientation,
                intrinsics_revision: frame.intrinsics_revision,
                ..Default::default()
            },
        );
        for index in 0..32 {
            let time = now.0 - 1_000_000 - (31 - index) * 400_000_000;
            peer.sync
                .observe(FourTimestampSample {
                    clock: ClockId(42),
                    t1: HostTime(time - 100_000),
                    t2_ns: time,
                    t3_ns: time,
                    t4: HostTime(time + 100_000),
                })
                .unwrap();
        }
        let mut old = frame.clone();
        old.session_id = first_session;
        assert!(process(PeerHandle(1), &mut peer, &bytes(old), &control, &config).is_err());
        process(PeerHandle(1), &mut peer, &bytes(frame), &control, &config).unwrap();
        assert!(matches!(input.try_recv(), Ok(Input::Observation(_))));
        assert_eq!(peer.wire_session, Some(next_session));
        assert_eq!(peer.session, SessionId(101));
    }
    #[test]
    fn missing_authorization_oversize_nan_and_bad_sessions_never_enter_mailbox() {
        let (mut peer, control, input) = fixture();
        let config = Config::default();
        let camera = mocap_synthetic_input::rig::ring(
            2,
            3.0,
            1.3,
            1.75,
            mocap_synthetic_input::rig::Resolution::Hd720,
        )
        .unwrap()
        .remove(0);
        let valid = crate::tests::frame(&camera, 1, 1, HostClock::now());
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &bytes(valid.clone()),
                &control,
                &config
            )
            .is_err()
        );
        peer.hello = true;
        peer.wire_session = Some(1);
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &vec![0; protocol::limits::MAX_MESSAGE_BYTES + 1],
                &control,
                &config
            )
            .is_err()
        );
        let mut nan = valid.clone();
        nan.joints[0].u = f32::NAN;
        assert!(process(PeerHandle(1), &mut peer, &bytes(nan), &control, &config).is_err());
        let mut bad_session = valid;
        bad_session.session_id = 2;
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &bytes(bad_session),
                &control,
                &config
            )
            .is_err()
        );
        assert!(input.try_recv().is_err());
    }
    #[test]
    fn unlocked_browser_observations_reach_mailbox_after_clock_lock() {
        let (mut peer, control, input) = fixture();
        peer.hello = true;
        peer.wire_session = Some(1);
        let camera = mocap_synthetic_input::rig::ring(
            2,
            3.0,
            1.3,
            1.75,
            mocap_synthetic_input::rig::Resolution::Hd720,
        )
        .unwrap()
        .remove(0);
        let now = HostClock::now();
        // The default estimator selects the lowest-RTT quarter of the window.
        for index in 0..32 {
            let time = now.0 - 1_000_000 - (31 - index) * 400_000_000;
            peer.sync
                .observe(FourTimestampSample {
                    clock: ClockId(42),
                    t1: HostTime(time - 100_000),
                    t2_ns: time,
                    t3_ns: time,
                    t4: HostTime(time + 100_000),
                })
                .unwrap();
        }
        assert_eq!(
            peer.sync.estimate(ClockId(42), now).quality,
            ClockQuality::Locked
        );
        let frame = crate::tests::frame(&camera, 1, 1, now);
        peer.cameras.insert(
            frame.camera_index,
            pb::CameraDescriptor {
                camera_index: frame.camera_index,
                camera_epoch: frame.camera_epoch,
                width: frame.image_width,
                height: frame.image_height,
                orientation: frame.orientation,
                intrinsics_revision: frame.intrinsics_revision,
                ..Default::default()
            },
        );
        process(
            PeerHandle(1),
            &mut peer,
            &bytes(frame),
            &control,
            &Config::default(),
        )
        .unwrap();
        assert!(matches!(input.try_recv(), Ok(Input::Observation(_))));
        let status = peer_status(&peer, "test device");
        assert_eq!(
            status["cameras"][0]["constraints"],
            serde_json::json!([
                "focus_unlocked",
                "exposure_unlocked",
                "white_balance_unlocked"
            ])
        );
    }
    #[test]
    fn detail_pixels_follow_joints_without_reapplying_mirrored_rotated_crop() {
        for orientation in [
            pb::Orientation::Orientation0,
            pb::Orientation::Orientation90,
            pb::Orientation::Orientation180,
            pb::Orientation::Orientation270,
        ] {
            let (mut peer, control, input) = fixture();
            peer.hello = true;
            peer.wire_session = Some(1);
            let camera = mocap_synthetic_input::rig::ring(
                2,
                3.0,
                1.3,
                1.75,
                mocap_synthetic_input::rig::Resolution::Hd720,
            )
            .unwrap()
            .remove(0);
            let now = HostClock::now();
            for index in 0..32 {
                let time = now.0 - 1_000_000 - (31 - index) * 400_000_000;
                peer.sync
                    .observe(FourTimestampSample {
                        clock: ClockId(42),
                        t1: HostTime(time - 100_000),
                        t2_ns: time,
                        t3_ns: time,
                        t4: HostTime(time + 100_000),
                    })
                    .unwrap();
            }
            let mut frame = crate::tests::frame(&camera, 1, 1, now);
            frame.orientation = orientation as i32;
            // A reflected 90-degree crop transform must remain metadata on ingest.
            frame.crop_to_image = Some(pb::Affine2D {
                a: 0.0,
                b: -2.0,
                tx: 1000.0,
                c: -2.0,
                d: 0.0,
                ty: 500.0,
            });
            frame.joints = vec![pb::JointObservation {
                joint: 9,
                u: 101.25,
                v: 222.75,
                score: 0.8,
                visibility: None,
            }];
            frame.details = vec![pb::JointObservation {
                joint: 0,
                ..frame.joints[0]
            }];
            peer.cameras.insert(
                frame.camera_index,
                pb::CameraDescriptor {
                    camera_index: frame.camera_index,
                    camera_epoch: frame.camera_epoch,
                    width: frame.image_width,
                    height: frame.image_height,
                    orientation: frame.orientation,
                    intrinsics_revision: frame.intrinsics_revision,
                    ..Default::default()
                },
            );
            process(
                PeerHandle(1),
                &mut peer,
                &bytes(frame),
                &control,
                &Config::default(),
            )
            .unwrap();
            let Input::Observation(obs) = input.try_recv().unwrap() else {
                panic!("observation")
            };
            assert_eq!(obs.details.len(), 1);
            assert_eq!(
                (obs.details[0].u, obs.details[0].v),
                (obs.joints[0].u, obs.joints[0].v)
            );
            assert_eq!((obs.details[0].u, obs.details[0].v), (101.25, 222.75));
        }
    }
    #[test]
    fn unlocked_controls_are_constraints_but_geometry_and_focus_still_must_match() {
        let camera = mocap_synthetic_input::rig::ring(
            2,
            3.0,
            1.3,
            1.75,
            mocap_synthetic_input::rig::Resolution::Hd720,
        )
        .unwrap()
        .remove(0);
        let frame =
            protocol::validate_pose2d_frame(&crate::tests::frame(&camera, 1, 1, HostClock::now()))
                .unwrap();
        let descriptor = pb::CameraDescriptor {
            camera_epoch: frame.camera_epoch,
            width: frame.image_size.width,
            height: frame.image_size.height,
            orientation: frame.orientation as i32,
            intrinsics_revision: frame.intrinsics_revision,
            ..Default::default()
        };
        assert_eq!(
            camera_constraints(&descriptor),
            [
                "focus_unlocked",
                "exposure_unlocked",
                "white_balance_unlocked"
            ]
        );
        assert!(descriptor_matches(&descriptor, &frame, None));
        assert!(descriptor_matches(
            &descriptor,
            &frame,
            Some(&FocusCondition::Auto)
        ));
        assert!(!descriptor_matches(
            &descriptor,
            &frame,
            Some(&FocusCondition::Manual { distance_m: 2.0 })
        ));
        assert!(!descriptor_matches(
            &descriptor,
            &frame,
            Some(&FocusCondition::Locked {
                setting_id: "fixed".into()
            })
        ));
        assert!(!descriptor_matches(
            &descriptor,
            &frame,
            Some(&FocusCondition::Unknown)
        ));
        let locked = pb::CameraDescriptor {
            focus_locked: true,
            exposure_locked: true,
            white_balance_locked: true,
            ..descriptor.clone()
        };
        assert!(camera_constraints(&locked).is_empty());
        assert!(descriptor_matches(
            &locked,
            &frame,
            Some(&FocusCondition::Manual { distance_m: 2.0 })
        ));
        assert!(!descriptor_matches(
            &locked,
            &frame,
            Some(&FocusCondition::Auto)
        ));
        for changed in [
            pb::CameraDescriptor {
                camera_epoch: descriptor.camera_epoch + 1,
                ..descriptor.clone()
            },
            pb::CameraDescriptor {
                width: descriptor.width + 1,
                ..descriptor.clone()
            },
            pb::CameraDescriptor {
                height: descriptor.height + 1,
                ..descriptor.clone()
            },
            pb::CameraDescriptor {
                orientation: pb::Orientation::Orientation90 as i32,
                ..descriptor.clone()
            },
            pb::CameraDescriptor {
                intrinsics_revision: descriptor.intrinsics_revision + 1,
                ..descriptor.clone()
            },
        ] {
            assert!(!descriptor_matches(&changed, &frame, None));
        }
    }
    #[test]
    fn unknown_mistlib_path_is_honest_and_observed_external_paths_are_rejected() {
        let path = PathInfo {
            local: None,
            remote: None,
            relayed: false,
        };
        assert!(path_allowed(&path));
        assert!(!path_allowed(&PathInfo {
            relayed: true,
            ..path.clone()
        }));
        assert!(!path_allowed(&PathInfo {
            remote: Some("198.51.100.1:9000".parse().unwrap()),
            ..path.clone()
        }));
        assert!(path_allowed(&PathInfo {
            remote: Some("192.168.1.2:9000".parse().unwrap()),
            ..path
        }));
    }

    #[test]
    fn calibration_needs_locked_clock_and_current_descriptor_and_valid_corners() {
        let (mut peer, control, input) = fixture();
        peer.hello = true;
        peer.wire_session = Some(1);
        peer.cameras.insert(
            0,
            pb::CameraDescriptor {
                camera_epoch: 1,
                width: 1280,
                height: 720,
                ..Default::default()
            },
        );
        let now = HostClock::now();
        let corners = pb::CalibrationObservation {
            camera_epoch: 1,
            sequence: 1,
            source_clock_id: 42,
            frame_timestamp_ns: now.0,
            board_id: "board".into(),
            corners: vec![pb::BoardCorner {
                id: 1,
                u: 120.0,
                v: 80.0,
            }],
            ..Default::default()
        };
        let wire = |c| {
            protocol::encode_envelope(&pb::Envelope {
                protocol_version: 1,
                body: Some(pb::envelope::Body::CalibrationObservation(c)),
            })
            .unwrap()
        };
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &wire(corners.clone()),
                &control,
                &Config::default()
            )
            .is_ok()
        );
        assert!(input.try_recv().is_err());
        for index in 0..32 {
            let time = now.0 - 1_000_000 - (31 - index) * 400_000_000;
            peer.sync
                .observe(FourTimestampSample {
                    clock: ClockId(42),
                    t1: HostTime(time - 100_000),
                    t2_ns: time,
                    t3_ns: time,
                    t4: HostTime(time + 100_000),
                })
                .unwrap();
        }
        let mut c = corners.clone();
        c.sequence = 2;
        process(
            PeerHandle(1),
            &mut peer,
            &wire(c.clone()),
            &control,
            &Config::default(),
        )
        .unwrap();
        assert!(
            matches!(input.try_recv(),Ok(Input::Calibration(v)) if v.key.device==DeviceId(1) && v.board_id=="board" && v.corners==vec![(1,120.0,80.0)] && (v.time.0-now.0).abs()<1000)
        );
        process(
            PeerHandle(1),
            &mut peer,
            &wire(c.clone()),
            &control,
            &Config::default(),
        )
        .unwrap();
        assert!(input.try_recv().is_err());
        c.camera_epoch = 2;
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &wire(c),
                &control,
                &Config::default()
            )
            .is_err()
        );
        let mut c = corners;
        c.sequence = 3;
        c.corners[0].u = f32::NAN;
        assert!(
            process(
                PeerHandle(1),
                &mut peer,
                &wire(c),
                &control,
                &Config::default()
            )
            .is_err()
        );
        assert!(input.try_recv().is_err());
    }
}
