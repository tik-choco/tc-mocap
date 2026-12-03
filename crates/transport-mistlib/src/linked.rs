//! Authenticated adapter and local pairing controls over bounded raw channels.
use crate::{MistlibConfig, MistlibError, MistlibNode, RawEvent, SignalingState};
use bytes::Bytes;
use mocap_core::DeviceId;
use mocap_link::{
    Action, ApprovedDevice, Context, Error, Invite, PcAuthority, PcIdentity, PcLink,
    SignalingSecret,
};
use mocap_transport::{
    Delivery, PathInfo, PeerHandle, PeerIdentity, TransportAdapter, TransportError, TransportEvent,
};
use serde::Serialize;
use std::{
    collections::{BTreeMap, VecDeque},
    sync::{Arc, Mutex},
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::{mpsc, watch};

const MAX_PEERS: usize = 8;
const QUEUE: usize = 128;

/// Durable approval writer. It must finish before an accepted record is queued.
pub type ApprovalStore =
    Arc<dyn Fn(&BTreeMap<u64, ApprovedDevice>) -> Result<(), Error> + Send + Sync>;

/// Owner-only durable secret writer. Rotation must complete this before changing live signaling.
pub type SecretStore = Arc<dyn Fn(&SignalingSecret) -> Result<(), Error> + Send + Sync>;

struct Rotation {
    secret: SignalingSecret,
    controls: Vec<RawSend>,
}

/// Raw unicast output. Deliberately has no Debug implementation.
pub struct RawSend {
    pub peer_id: String,
    pub delivery: Delivery,
    pub bytes: Bytes,
}

/// Pairing control failure with redacted error text.
#[derive(Debug, thiserror::Error)]
pub enum LinkedError {
    #[error(transparent)]
    Link(#[from] Error),
    #[error(transparent)]
    Mistlib(#[from] MistlibError),
}

/// Public invitation metadata; contains no token or URL.
#[derive(Clone, Serialize)]
pub struct InviteInfo {
    pub invite_id: String,
    pub expires_at_ms: u64,
}
/// A connection-bound SAS request.
#[derive(Clone, Serialize)]
pub struct PendingInfo {
    pub pending_id: String,
    pub label: String,
    pub sas: String,
    pub device_id: String,
}
/// Public approved-device metadata.
#[derive(Clone, Serialize)]
pub struct DeviceInfo {
    pub device_id: String,
    pub label: String,
    pub key_fingerprint: String,
    pub connected: bool,
}
/// Admin pairing state, excluding the invite secret.
#[derive(Clone, Serialize)]
pub struct PairingState {
    pub pairing_open: bool,
    pub expires_at_ms: Option<u64>,
    pub pending: Vec<PendingInfo>,
    pub devices: Vec<DeviceInfo>,
}
/// Local signaling lifecycle; connected does not attest to a relay connection.
#[derive(Clone, Serialize)]
pub struct LinkStatus {
    pub signaling: &'static str,
    pub room_joined: bool,
}

struct Peer {
    link: PcLink,
    pending: Option<PendingInfo>,
    device_id: Option<u64>,
    handshake_count: u8,
    handshake_window: u64,
}
struct State {
    identity: Arc<PcIdentity>,
    authority: PcAuthority,
    room: String,
    secret: SignalingSecret,
    pc_peer_id: String,
    peers: BTreeMap<String, Peer>,
    attempts: BTreeMap<String, (u64, u8)>,
    disconnects: VecDeque<TransportEvent>,
    invite: Option<Invite>,
    invite_info: Option<InviteInfo>,
    persist: ApprovalStore,
    persist_secret: SecretStore,
    rotation: Option<mpsc::Sender<Rotation>>,
    rotating: bool,
    events: Option<mpsc::Sender<TransportEvent>>,
    outbound: mpsc::Sender<RawSend>,
    status: LinkStatus,
    stopped: bool,
}

/// Runs one cryptographic link per raw peer; routing IDs never authenticate peers.
pub struct LinkedTransport {
    state: Arc<Mutex<State>>,
    inbound: Mutex<Option<mpsc::Receiver<RawEvent>>>,
    stop: watch::Sender<bool>,
}

fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |t| t.as_secs())
}
fn link_delivery(d: Delivery) -> mocap_link::Delivery {
    match d {
        Delivery::Reliable => mocap_link::Delivery::Reliable,
        Delivery::Unreliable => mocap_link::Delivery::Unreliable,
    }
}
fn transport_delivery(d: mocap_link::Delivery) -> Delivery {
    match d {
        mocap_link::Delivery::Reliable => Delivery::Reliable,
        mocap_link::Delivery::Unreliable => Delivery::Unreliable,
    }
}
fn fingerprint(public: &[u8]) -> String {
    hex::encode(mocap_link::crypto::hash(public))
}
fn random_id() -> Result<String, Error> {
    Ok(hex::encode(mocap_link::crypto::random::<16>()?))
}

impl LinkedTransport {
    /// Creates an adapter over caller-owned bounded raw channels (also for offline tests).
    pub fn with_raw(
        identity: Arc<PcIdentity>,
        authority: PcAuthority,
        secret: SignalingSecret,
        pc_peer_id: String,
        persist: ApprovalStore,
        inbound: mpsc::Receiver<RawEvent>,
        outbound: mpsc::Sender<RawSend>,
    ) -> Result<Self, Error> {
        Self::with_raw_v2(
            identity,
            authority,
            secret,
            pc_peer_id,
            persist,
            Arc::new(|_| Ok(())),
            inbound,
            outbound,
        )
    }

    /// Caller-owned transport with explicit durable rotation persistence.
    #[allow(clippy::too_many_arguments)]
    pub fn with_raw_v2(
        identity: Arc<PcIdentity>,
        authority: PcAuthority,
        secret: SignalingSecret,
        pc_peer_id: String,
        persist: ApprovalStore,
        persist_secret: SecretStore,
        inbound: mpsc::Receiver<RawEvent>,
        outbound: mpsc::Sender<RawSend>,
    ) -> Result<Self, Error> {
        let room = secret.room_id()?;
        // Validate routing context before any invitation can be generated.
        PcLink::new(
            identity.clone(),
            authority.clone(),
            Context {
                room: room.clone(),
                pc_peer_id: pc_peer_id.clone(),
                device_peer_id: "validation".into(),
            },
            now(),
        )?;
        let (stop, _) = watch::channel(false);
        Ok(Self {
            state: Arc::new(Mutex::new(State {
                identity,
                authority,
                room,
                secret,
                pc_peer_id,
                peers: BTreeMap::new(),
                attempts: BTreeMap::new(),
                disconnects: VecDeque::new(),
                invite: None,
                invite_info: None,
                persist,
                persist_secret,
                rotation: None,
                rotating: false,
                events: None,
                outbound,
                status: LinkStatus {
                    signaling: "starting",
                    room_joined: false,
                },
                stopped: false,
            })),
            inbound: Mutex::new(Some(inbound)),
            stop,
        })
    }

    /// Starts the real node. Call within a Tokio runtime, off the UI thread.
    #[allow(clippy::too_many_arguments)]
    pub fn native_v2(
        config: MistlibConfig,
        identity: Arc<PcIdentity>,
        authority: PcAuthority,
        secret: SignalingSecret,
        pc_peer_id: String,
        persist: ApprovalStore,
        persist_secret: SecretStore,
    ) -> Result<Self, LinkedError> {
        tokio::runtime::Handle::try_current().map_err(|_| MistlibError::Runtime)?;
        let (mut node, mut node_events) = MistlibNode::start(
            config.with_signaling_secret(&secret)?,
            pc_peer_id.clone(),
            secret.room_id()?,
        )?;
        let (inbound_tx, inbound) = mpsc::channel(QUEUE);
        let (outbound, mut rx) = mpsc::channel::<RawSend>(QUEUE);
        let (rotation_tx, mut rotations) = mpsc::channel::<Rotation>(1);
        let adapter = Self::with_raw_v2(
            identity,
            authority,
            secret,
            pc_peer_id.clone(),
            persist,
            persist_secret,
            inbound,
            outbound,
        )?;
        adapter.state.lock().map_err(|_| Error::Store)?.rotation = Some(rotation_tx);
        let state = adapter.state.clone();
        let mut stop = adapter.stop.subscribe();
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    biased;
                    _ = stop.changed() => break,
                    rotation = rotations.recv() => {
                        let Some(rotation) = rotation else { break };
                        // Only authenticated remaining peers receive the new secret. App sends
                        // queued for the old room are discarded before the teardown barrier.
                        while rx.try_recv().is_ok() {}
                        for control in rotation.controls {
                            let _ = node.send(&control.peer_id, control.delivery, control.bytes).await;
                        }
                        // The native API acknowledges enqueue, not receipt. Offline or failed
                        // recipients must pair again; no old-secret fallback is retained.
                        tokio::time::sleep(Duration::from_millis(150)).await;
                        if node.shutdown().is_err() { break; }
                        let restarted = config.with_signaling_secret(&rotation.secret)
                            .and_then(|config| rotation.secret.room_id().map_err(|_| MistlibError::Config)
                                .and_then(|room| MistlibNode::start(config, pc_peer_id.clone(), room)));
                        match restarted {
                            Ok((new_node, new_events)) => {
                                node = new_node; node_events = new_events;
                                if inbound_tx.try_send(RawEvent::RoomReinitialized).is_err() { break; }
                            }
                            Err(_) => break,
                        }
                    }
                    request = rx.recv() => {
                        let Some(request) = request else {break};
                        if state.lock().map_or(true, |s| s.rotating) { continue; }
                        let delivery = request.delivery;
                        if let Err(error) = node.send(&request.peer_id,delivery,request.bytes).await
                            && !(delivery == Delivery::Unreliable && error == MistlibError::Superseded)
                            && let Ok(mut state) = state.lock() { state.drop_peer(&request.peer_id,"send_failed"); }
                    }
                    event = node_events.recv() => {
                        let Some(event) = event else { break };
                        if inbound_tx.try_send(event).is_err() { break; }
                    }
                }
            }
            let _ = node.shutdown();
            if let Ok(mut state) = state.lock() {
                state.fail_closed("transport_stopped");
            }
        });
        Ok(adapter)
    }

    /// Opens the sole single-use 120-second invite.
    pub fn open_invite(&self, now: u64) -> Result<InviteInfo, Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        if s.stopped || s.rotating {
            return Err(Error::Closed);
        }
        let invite = Invite::new(
            s.secret.clone(),
            s.pc_peer_id.clone(),
            s.identity.public_key(),
            now,
        )?;
        let info = InviteInfo {
            invite_id: random_id()?,
            expires_at_ms: invite.expires_at * 1000,
        };
        s.authority.open(invite.clone())?;
        s.invite = Some(invite);
        s.invite_info = Some(info.clone());
        Ok(info)
    }
    /// Destroys the invitation; already-consumed pending requests remain actionable.
    pub fn close_invite(&self) -> Result<(), Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        s.authority.close_invite()?;
        s.invite = None;
        s.invite_info = None;
        Ok(())
    }
    /// Returns the secret-bearing URL exclusively for the protected QR renderer.
    pub fn invite_url(&self, pwa_url: &str, now: u64) -> Result<String, Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        s.tick(now);
        s.invite.as_ref().ok_or(Error::NotReady)?.to_url(pwa_url)
    }
    /// Returns public pending requests and durable approvals.
    pub fn pairing_state(&self, now: u64) -> Result<PairingState, Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        s.tick(now);
        Ok(PairingState {
            pairing_open: s.invite.is_some(),
            expires_at_ms: s.invite_info.as_ref().map(|i| i.expires_at_ms),
            pending: s.peers.values().filter_map(|p| p.pending.clone()).collect(),
            devices: s
                .authority
                .approved()?
                .into_iter()
                .map(|(id, d)| DeviceInfo {
                    device_id: id.to_string(),
                    label: d.label,
                    key_fingerprint: fingerprint(&d.public_key),
                    connected: s.peers.values().any(|p| p.device_id == Some(id)),
                })
                .collect(),
        })
    }
    /// Returns local startup/connection status without raw routing IDs.
    pub fn link_status(&self) -> LinkStatus {
        self.state
            .lock()
            .map(|s| s.status.clone())
            .unwrap_or(LinkStatus {
                signaling: "failed",
                room_joined: false,
            })
    }

    /// Durably approves the exact pending connection after local SAS confirmation.
    pub fn approve(&self, pending_id: &str, now: u64) -> Result<(), Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        s.tick(now);
        let peer = s.pending_peer(pending_id)?;
        let (id, device) = s
            .peers
            .get(&peer)
            .and_then(|p| p.link.pending_device())
            .ok_or(Error::NotReady)?;
        let before = s.authority.approved()?;
        if before
            .get(&id)
            .is_some_and(|d| d.public_key != device.public_key)
        {
            return Err(Error::Invalid);
        }
        let mut after = before.clone();
        after.insert(id, device);
        if after.len() > 256 {
            return Err(Error::Invalid);
        }
        let started = std::time::Instant::now();
        (s.persist)(&after)?;
        let approved_at = now
            .saturating_add(started.elapsed().as_secs())
            .max(self::now());
        let actions = s
            .peers
            .get_mut(&peer)
            .ok_or(Error::NotReady)?
            .link
            .approve(approved_at);
        // Storage can take long enough to cross the pending deadline.
        if !actions.iter().any(|a| matches!(a, Action::Accepted { .. })) {
            if let Err(error) = (s.persist)(&before) {
                s.stopped = true;
                s.status = LinkStatus {
                    signaling: "failed",
                    room_joined: false,
                };
                let _ = s.authority.close_invite();
                s.invite = None;
                s.invite_info = None;
                let peers: Vec<_> = s.peers.keys().cloned().collect();
                for peer in peers {
                    s.drop_peer(&peer, "approval_rollback_failed");
                }
                let _ = self.stop.send(true);
                return Err(error);
            }
            s.authority.restore(before)?;
            s.actions(&peer, actions, Delivery::Reliable);
            return Err(Error::Expired);
        }
        s.actions(&peer, actions, Delivery::Reliable);
        Ok(())
    }
    /// Rejects the exact pending connection and queues authenticated rejection.
    pub fn reject(&self, pending_id: &str, now: u64) -> Result<(), Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        s.tick(now);
        let peer = s.pending_peer(pending_id)?;
        let actions = s
            .peers
            .get_mut(&peer)
            .ok_or(Error::NotReady)?
            .link
            .reject(now);
        s.actions(&peer, actions, Delivery::Reliable);
        Ok(())
    }
    /// Persists revocation and a fresh signaling secret, then rebuilds the room.
    pub fn revoke(&self, device_id: u64, now: u64) -> Result<(), Error> {
        let mut s = self.state.lock().map_err(|_| Error::Store)?;
        if s.stopped || s.rotating {
            return Err(Error::Closed);
        }
        let mut after = s.authority.approved()?;
        if after.remove(&device_id).is_none() {
            return Err(Error::NotReady);
        }
        let secret = SignalingSecret::generate()?;
        let room = secret.room_id()?;
        // Write the new scope first. A crash or approval-write failure must
        // never restore a successful revocation under the old, known PSK.
        let persisted = (s.persist_secret)(&secret).and_then(|()| (s.persist)(&after));
        if let Err(error) = persisted {
            s.fail_closed("revocation_store_failed");
            let _ = self.stop.send(true);
            return Err(error);
        }
        let mut controls = Vec::new();
        for (peer_id, peer) in &mut s.peers {
            if peer.device_id == Some(device_id) {
                for action in peer.link.close(now) {
                    if let Action::Send { bytes, .. } = action {
                        controls.push(RawSend {
                            peer_id: peer_id.clone(),
                            delivery: Delivery::Reliable,
                            bytes: bytes.into(),
                        });
                    }
                }
            } else if peer.device_id.is_some_and(|id| after.contains_key(&id))
                && let Ok(bytes) = peer.link.rotate(&secret, now)
            {
                controls.push(RawSend {
                    peer_id: peer_id.clone(),
                    delivery: Delivery::Reliable,
                    bytes: bytes.into(),
                });
            }
        }
        if let Err(error) = s.authority.revoke(device_id) {
            s.fail_closed("revocation_failed");
            let _ = self.stop.send(true);
            return Err(error);
        }
        let _ = s.authority.close_invite();
        s.invite = None;
        s.invite_info = None;
        let peers: Vec<_> = s.peers.keys().cloned().collect();
        for peer in peers {
            s.drop_peer(&peer, "signaling_secret_rotated");
        }
        s.secret = secret.clone();
        s.room = room;
        s.attempts.clear();
        s.status = LinkStatus {
            signaling: "connecting",
            room_joined: false,
        };
        if let Some(rotation) = &s.rotation {
            if rotation.try_send(Rotation { secret, controls }).is_err() {
                s.fail_closed("rotation_queue_failed");
                let _ = self.stop.send(true);
                return Err(Error::Closed);
            }
            s.rotating = true;
        } else {
            // Injected transports own their teardown; expose only signed controls.
            for control in controls {
                if s.outbound.try_send(control).is_err() {
                    s.fail_closed("rotation_queue_failed");
                    let _ = self.stop.send(true);
                    return Err(Error::Closed);
                }
            }
        }
        Ok(())
    }
}

impl State {
    fn fail_closed(&mut self, reason: &str) {
        self.stopped = true;
        self.rotating = false;
        self.status = LinkStatus {
            signaling: "failed",
            room_joined: false,
        };
        let _ = self.authority.close_invite();
        self.invite = None;
        self.invite_info = None;
        let peers: Vec<_> = self.peers.keys().cloned().collect();
        for peer in peers {
            self.drop_peer(&peer, reason);
        }
    }
    fn pending_peer(&self, id: &str) -> Result<String, Error> {
        self.peers
            .iter()
            .find(|(_, p)| p.pending.as_ref().is_some_and(|p| p.pending_id == id))
            .map(|(k, _)| k.clone())
            .ok_or(Error::NotReady)
    }
    fn emit(&mut self, event: TransportEvent) -> bool {
        self.flush_disconnects();
        if !self.disconnects.is_empty() {
            return false;
        }
        self.events
            .as_ref()
            .is_some_and(|tx| tx.try_send(event).is_ok())
    }
    fn flush_disconnects(&mut self) {
        let Some(tx) = &self.events else {
            return;
        };
        while let Some(event) = self.disconnects.pop_front() {
            match tx.try_send(event) {
                Ok(()) => {}
                Err(mpsc::error::TrySendError::Full(event)) => {
                    self.disconnects.push_front(event);
                    break;
                }
                Err(mpsc::error::TrySendError::Closed(_)) => {
                    self.disconnects.clear();
                    break;
                }
            }
        }
    }
    fn drop_peer(&mut self, peer: &str, reason: &str) {
        if let Some(p) = self.peers.remove(peer)
            && let Some(id) = p.device_id
        {
            self.disconnects.push_back(TransportEvent::Disconnected {
                peer: PeerHandle(id),
                reason: reason.into(),
            });
            self.flush_disconnects();
        }
        if self.status.room_joined && !self.peers.values().any(|p| p.device_id.is_some()) {
            self.status.signaling = "connecting";
        }
    }
    fn actions(&mut self, peer: &str, actions: Vec<Action>, delivery: Delivery) {
        for action in actions {
            match action {
                Action::Send { delivery, bytes } => {
                    if self
                        .outbound
                        .try_send(RawSend {
                            peer_id: peer.into(),
                            delivery: transport_delivery(delivery),
                            bytes: bytes.into(),
                        })
                        .is_err()
                    {
                        self.drop_peer(peer, "send_queue_full");
                        break;
                    }
                }
                Action::Deliver(bytes) => {
                    if let Some(id) = self.peers.get(peer).and_then(|p| p.device_id)
                        && !self.emit(TransportEvent::Message {
                            peer: PeerHandle(id),
                            delivery,
                            payload: bytes.into(),
                        })
                        && delivery == Delivery::Reliable
                    {
                        self.drop_peer(peer, "event_queue_full");
                        break;
                    }
                }
                Action::PairingPending {
                    device_id,
                    sas,
                    label,
                } => {
                    self.invite = None;
                    self.invite_info = None;
                    let Ok(pending_id) = random_id() else {
                        self.drop_peer(peer, "randomness_failed");
                        break;
                    };
                    if let Some(p) = self.peers.get_mut(peer) {
                        p.pending = Some(PendingInfo {
                            pending_id,
                            label,
                            sas,
                            device_id: device_id.to_string(),
                        });
                    }
                }
                Action::Accepted { device_id, .. } => {
                    let Ok(approved) = self.authority.approved() else {
                        self.drop_peer(peer, "store_failed");
                        break;
                    };
                    let Some(device) = approved.get(&device_id) else {
                        self.drop_peer(peer, "approval_missing");
                        break;
                    };
                    // A handle denotes one live session; replace a former connection explicitly.
                    let others: Vec<_> = self
                        .peers
                        .iter()
                        .filter(|(k, p)| k.as_str() != peer && p.device_id == Some(device_id))
                        .map(|(k, _)| k.clone())
                        .collect();
                    for old in others {
                        if let Some(p) = self.peers.get_mut(&old) {
                            let closed = p.link.close(now());
                            self.actions(&old, closed, Delivery::Reliable);
                        }
                    }
                    if let Some(p) = self.peers.get_mut(peer) {
                        p.device_id = Some(device_id);
                        p.pending = None;
                    }
                    if !self.emit(TransportEvent::Connected {
                        peer: PeerHandle(device_id),
                        identity: PeerIdentity {
                            device: DeviceId(device_id),
                            key_fingerprint: fingerprint(&device.public_key),
                        },
                        path: PathInfo {
                            local: None,
                            remote: None,
                            relayed: false,
                        },
                    }) {
                        self.drop_peer(peer, "event_queue_full");
                        break;
                    }
                    self.status.signaling = "connected";
                }
                Action::Closed { reason } => {
                    if reason == Error::Authentication {
                        // The authority may have exhausted its shared MAC budget.
                        // Close locally too rather than render a stale invitation.
                        let _ = self.authority.close_invite();
                        self.invite = None;
                        self.invite_info = None;
                    }
                    self.drop_peer(peer, &reason.to_string());
                }
                Action::SignalingSecretRotated { .. } => {
                    self.drop_peer(peer, "unexpected_rotation");
                }
            }
        }
    }
    fn tick(&mut self, now: u64) {
        self.flush_disconnects();
        if self.invite.as_ref().is_some_and(|i| now >= i.expires_at) {
            let _ = self.authority.close_invite();
            self.invite = None;
            self.invite_info = None;
        }
        let peers: Vec<_> = self.peers.keys().cloned().collect();
        for peer in peers {
            if let Some(p) = self.peers.get_mut(&peer) {
                let actions = p.link.tick(now);
                self.actions(&peer, actions, Delivery::Reliable)
            }
        }
    }
    fn raw(&mut self, event: RawEvent, now: u64) {
        if self.stopped || (self.rotating && !matches!(&event, RawEvent::RoomReinitialized)) {
            return;
        }
        match event {
            RawEvent::RoomReinitialized => {
                self.rotating = false;
            }
            RawEvent::PeerConnected { peer_id } => {
                if crate::config::validate_id(&peer_id).is_err() || peer_id == self.pc_peer_id {
                    return;
                }
                if self.peers.len() + self.disconnects.len() >= MAX_PEERS
                    || self.peers.contains_key(&peer_id)
                {
                    return;
                }
                self.attempts
                    .retain(|_, (started, _)| now.saturating_sub(*started) < 10);
                if self.attempts.len() >= 64 && !self.attempts.contains_key(&peer_id) {
                    return;
                }
                let attempt = self.attempts.entry(peer_id.clone()).or_insert((now, 0));
                attempt.1 = attempt.1.saturating_add(1);
                if attempt.1 > 4 {
                    return;
                }
                if let Ok(link) = PcLink::new(
                    self.identity.clone(),
                    self.authority.clone(),
                    Context {
                        room: self.room.clone(),
                        pc_peer_id: self.pc_peer_id.clone(),
                        device_peer_id: peer_id.clone(),
                    },
                    now,
                ) {
                    self.peers.insert(
                        peer_id,
                        Peer {
                            link,
                            pending: None,
                            device_id: None,
                            handshake_count: 0,
                            handshake_window: now,
                        },
                    );
                }
            }
            RawEvent::PeerDisconnected { peer_id } => {
                self.drop_peer(&peer_id, "transport_disconnected")
            }
            RawEvent::Message {
                peer_id,
                delivery,
                bytes,
            } => {
                let Some(p) = self.peers.get_mut(&peer_id) else {
                    return;
                };
                if p.device_id.is_none() {
                    if now.saturating_sub(p.handshake_window) >= 10 {
                        p.handshake_window = now;
                        p.handshake_count = 0;
                    }
                    p.handshake_count = p.handshake_count.saturating_add(1);
                    if p.handshake_count > 8 {
                        self.drop_peer(&peer_id, "handshake_rate_limit");
                        return;
                    }
                }
                // Raw application frames have no v1 channel header. Native callbacks
                // do not expose channel mode, so unknown receives remain Reliable.
                let received = delivery.unwrap_or(Delivery::Reliable);
                let actions = match delivery {
                    Some(d) => p.link.handle_on(link_delivery(d), &bytes, now),
                    None => p.link.handle(&bytes, now),
                };
                self.actions(&peer_id, actions, received);
            }
            RawEvent::Signaling { state } => match state {
                SignalingState::RoomJoined => {
                    self.status = LinkStatus {
                        signaling: "connecting",
                        room_joined: true,
                    }
                }
                SignalingState::AllConnectionsLost => {
                    let peers: Vec<_> = self.peers.keys().cloned().collect();
                    for peer in peers {
                        self.drop_peer(&peer, "connections_lost")
                    }
                    self.status.signaling = "connecting";
                }
                _ => {
                    let peers: Vec<_> = self.peers.keys().cloned().collect();
                    for peer in peers {
                        self.drop_peer(&peer, "signaling_failed")
                    }
                    self.status = LinkStatus {
                        signaling: "failed",
                        room_joined: false,
                    };
                    self.stopped = true;
                }
            },
        }
    }
}

impl TransportAdapter for LinkedTransport {
    fn kind(&self) -> &'static str {
        "mistlib"
    }
    fn start(&self, events: mpsc::Sender<TransportEvent>) -> Result<(), TransportError> {
        tokio::runtime::Handle::try_current()
            .map_err(|_| TransportError::Unavailable("Tokio runtime required".into()))?;
        let mut s = self
            .state
            .lock()
            .map_err(|_| TransportError::Unavailable("link store failed".into()))?;
        if s.stopped {
            return Err(TransportError::Unavailable("link stopped".into()));
        }
        let mut rx = self
            .inbound
            .lock()
            .map_err(|_| TransportError::Unavailable("link store failed".into()))?
            .take()
            .ok_or_else(|| TransportError::Unavailable("link already started".into()))?;
        s.events = Some(events);
        drop(s);
        let state = self.state.clone();
        let mut stop = self.stop.subscribe();
        let stop_tx = self.stop.clone();
        tokio::spawn(async move {
            let mut timer = tokio::time::interval(Duration::from_secs(1));
            loop {
                tokio::select! {
                    _=stop.changed()=>break,
                    event=rx.recv()=>{let Ok(mut s)=state.lock() else{break};match event{Some(event)=>s.raw(event,now()),None=>{s.raw(RawEvent::Signaling{state:SignalingState::Stopped},now());break}}if s.stopped{break}},
                    _=timer.tick()=>{if let Ok(mut s)=state.lock(){s.tick(now());if s.stopped{break}}},
                }
            }
            let _ = stop_tx.send(true);
            // Preserve bounded disconnect notifications even if the consumer was flooded.
            let deferred = state.lock().ok().and_then(|mut s| {
                let tx = s.events.clone()?;
                Some((tx, std::mem::take(&mut s.disconnects)))
            });
            if let Some((tx, events)) = deferred {
                for event in events {
                    if tokio::time::timeout(Duration::from_secs(5), tx.send(event))
                        .await
                        .is_err()
                    {
                        break;
                    }
                }
            }
        });
        Ok(())
    }
    fn send(
        &self,
        peer: PeerHandle,
        delivery: Delivery,
        payload: Bytes,
    ) -> Result<(), TransportError> {
        if payload.len() > mocap_link::MAX_PLAINTEXT {
            return Err(TransportError::TooLarge {
                size: payload.len(),
                limit: mocap_link::MAX_PLAINTEXT,
            });
        }
        let mut s = self
            .state
            .lock()
            .map_err(|_| TransportError::Unavailable("link store failed".into()))?;
        let (id, p) = s
            .peers
            .iter_mut()
            .find(|(_, p)| p.device_id == Some(peer.0))
            .ok_or(TransportError::UnknownPeer)?;
        let id = id.clone();
        let bytes = match p.link.seal(link_delivery(delivery), &payload, now()) {
            Ok(bytes) => bytes,
            Err(error) => {
                if error != Error::NotReady {
                    s.drop_peer(&id, "link_send_failed")
                };
                return Err(TransportError::Unavailable(error.to_string()));
            }
        };
        if let Err(error) = s.outbound.try_send(RawSend {
            peer_id: id.clone(),
            delivery,
            bytes: bytes.into(),
        }) {
            if delivery == Delivery::Unreliable
                && matches!(error, mpsc::error::TrySendError::Full(_))
            {
                // Discard the newest raw record when the injected output queue is full.
                return Ok(());
            }
            s.drop_peer(&id, "send_queue_full");
            return Err(TransportError::QueueFull);
        }
        Ok(())
    }
    fn close(&self, peer: PeerHandle, _reason: &str) {
        if let Ok(mut s) = self.state.lock() {
            let id = s
                .peers
                .iter()
                .find(|(_, p)| p.device_id == Some(peer.0))
                .map(|(id, _)| id.clone());
            if let Some(id) = id
                && let Some(p) = s.peers.get_mut(&id)
            {
                let actions = p.link.close(now());
                s.actions(&id, actions, Delivery::Reliable);
            }
        }
    }
    fn shutdown(&self) {
        if let Ok(mut s) = self.state.lock() {
            s.stopped = true;
            s.status = LinkStatus {
                signaling: "failed",
                room_joined: false,
            };
            let peers: Vec<_> = s.peers.keys().cloned().collect();
            for peer in peers {
                s.drop_peer(&peer, "shutdown");
            }
        }
        let _ = self.stop.send(true);
    }
}
impl Drop for LinkedTransport {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_link::DeviceLink;

    struct Fixture {
        pc: LinkedTransport,
        device: DeviceLink,
        device_identity: Arc<PcIdentity>,
        resume: Option<mocap_link::ResumeRecord>,
        raw_in: mpsc::Sender<RawEvent>,
        raw_out: mpsc::Receiver<RawSend>,
        events: mpsc::Receiver<TransportEvent>,
        device_id: u64,
    }
    impl Fixture {
        async fn new(persist: ApprovalStore) -> Self {
            let identity = Arc::new(PcIdentity::generate().unwrap().0);
            let device_identity = Arc::new(PcIdentity::generate().unwrap().0);
            let device_id = mocap_link::crypto::device_id(&device_identity.public_key());
            let (raw_in, inbound) = mpsc::channel(QUEUE);
            let (outbound, raw_out) = mpsc::channel(QUEUE);
            let pc = LinkedTransport::with_raw(
                identity,
                PcAuthority::new(),
                SignalingSecret::from_bytes([3; 32]),
                "pc-test".into(),
                persist,
                inbound,
                outbound,
            )
            .unwrap();
            let (events_tx, events) = mpsc::channel(QUEUE);
            pc.start(events_tx).unwrap();
            pc.open_invite(now()).unwrap();
            let invite = Invite::parse(
                &pc.invite_url("https://example.com/app/", now()).unwrap(),
                now(),
            )
            .unwrap();
            let device = DeviceLink::pair(
                device_identity.clone(),
                invite,
                "phone-test".into(),
                "phone-a".into(),
            )
            .unwrap();
            raw_in
                .send(RawEvent::PeerConnected {
                    peer_id: "phone-test".into(),
                })
                .await
                .unwrap();
            Self {
                pc,
                device,
                device_identity,
                resume: None,
                raw_in,
                raw_out,
                events,
                device_id,
            }
        }
        async fn submit(&self, bytes: Vec<u8>, delivery: Option<Delivery>) {
            self.raw_in
                .send(RawEvent::Message {
                    peer_id: "phone-test".into(),
                    delivery,
                    bytes: bytes.into(),
                })
                .await
                .unwrap();
        }
        async fn outbound(&mut self) -> RawSend {
            tokio::time::timeout(Duration::from_secs(2), self.raw_out.recv())
                .await
                .unwrap()
                .unwrap()
        }
        async fn pending(&mut self) -> PendingInfo {
            for action in self.device.start(now()).unwrap() {
                if let Action::Send { bytes, .. } = action {
                    self.submit(bytes, None).await
                }
            }
            let server = self.outbound().await;
            for action in self.device.handle(&server.bytes, now()) {
                if let Action::Send { bytes, .. } = action {
                    self.submit(bytes, None).await
                }
            }
            let status = self.outbound().await;
            let actions = self.device.handle(&status.bytes, now());
            let sas = actions
                .into_iter()
                .find_map(|a| match a {
                    Action::PairingPending { sas, .. } => Some(sas),
                    _ => None,
                })
                .unwrap();
            for _ in 0..100 {
                let state = self.pc.pairing_state(now()).unwrap();
                if let Some(pending) = state.pending.first() {
                    assert_eq!(pending.sas, sas);
                    assert!(!state.pairing_open);
                    return pending.clone();
                }
                tokio::task::yield_now().await;
            }
            panic!("pending not published")
        }
        async fn approve(&mut self) {
            let pending = self.pending().await;
            assert!(self.events.try_recv().is_err());
            self.pc.approve(&pending.pending_id, now()).unwrap();
            let accepted = self.outbound().await;
            let actions = self.device.handle(&accepted.bytes, now());
            assert!(actions.iter().any(|a| matches!(a, Action::Accepted { .. })));
            self.resume = actions.into_iter().find_map(|a| match a {
                Action::Accepted { resume, .. } => resume,
                _ => None,
            });
            let event = self.events.recv().await.unwrap();
            assert!(
                matches!(event,TransportEvent::Connected{peer,identity,..} if peer.0==self.device_id && identity.device.0==self.device_id)
            );
        }
        async fn event(&mut self) -> TransportEvent {
            tokio::time::timeout(Duration::from_secs(2), self.events.recv())
                .await
                .unwrap()
                .unwrap()
        }
    }

    #[tokio::test]
    async fn approved_link_preserves_raw_bytes_on_both_channels_and_revocation_closes() {
        let persisted = Arc::new(Mutex::new(BTreeMap::<u64, ApprovedDevice>::new()));
        let store = persisted.clone();
        let mut f = Fixture::new(Arc::new(move |devices| {
            *store.lock().unwrap() = devices.clone();
            Ok(())
        }))
        .await;
        f.approve().await;
        assert!(persisted.lock().unwrap().contains_key(&f.device_id));
        for delivery in [Delivery::Reliable, Delivery::Unreliable] {
            let raw = f
                .device
                .seal(link_delivery(delivery), b"envelope", now())
                .unwrap();
            assert_eq!(raw, b"envelope");
            f.submit(raw, Some(delivery)).await;
            assert!(
                matches!(f.event().await,TransportEvent::Message{delivery:d,payload,..} if d==delivery && payload==Bytes::from_static(b"envelope"))
            );
            f.pc.send(
                PeerHandle(f.device_id),
                delivery,
                Bytes::from_static(b"control"),
            )
            .unwrap();
            let raw = f.outbound().await;
            assert_eq!(raw.delivery, delivery);
            assert!(
                f.device
                    .handle(&raw.bytes, now())
                    .iter()
                    .any(|a| matches!(a,Action::Deliver(bytes) if bytes==b"control"))
            );
        }
        f.pc.revoke(f.device_id, now()).unwrap();
        assert!(persisted.lock().unwrap().is_empty());
        let closed = f.outbound().await;
        let actions = f.device.handle(&closed.bytes, now());
        assert!(actions.iter().any(|a| matches!(a, Action::Closed { .. })));
        assert!(
            !actions
                .iter()
                .any(|a| matches!(a, Action::SignalingSecretRotated { .. }))
        );
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
        assert!(
            f.pc.send(PeerHandle(f.device_id), Delivery::Reliable, Bytes::new())
                .is_err()
        );
    }

    #[tokio::test]
    async fn approved_key_resumes_without_new_invite_or_sas() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        f.raw_in
            .send(RawEvent::PeerDisconnected {
                peer_id: "phone-test".into(),
            })
            .await
            .unwrap();
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
        f.device = DeviceLink::resume(
            f.device_identity.clone(),
            f.resume.take().unwrap(),
            "phone-test".into(),
            "phone-a".into(),
        )
        .unwrap();
        f.raw_in
            .send(RawEvent::PeerConnected {
                peer_id: "phone-test".into(),
            })
            .await
            .unwrap();
        for action in f.device.start(now()).unwrap() {
            if let Action::Send { bytes, .. } = action {
                f.submit(bytes, None).await
            }
        }
        let server = f.outbound().await;
        for action in f.device.handle(&server.bytes, now()) {
            if let Action::Send { bytes, .. } = action {
                f.submit(bytes, None).await
            }
        }
        let accepted = f.outbound().await;
        assert!(
            f.device
                .handle(&accepted.bytes, now())
                .iter()
                .any(|a| matches!(a, Action::Accepted { .. }))
        );
        assert!(matches!(f.event().await, TransportEvent::Connected { .. }));
        assert!(f.pc.pairing_state(now()).unwrap().pending.is_empty());
    }

    #[tokio::test]
    async fn revocation_rotates_secret_only_to_remaining_approved_connections() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        let saved = Arc::new(Mutex::new(None));
        let writer = saved.clone();
        let old_room = f.pc.state.lock().unwrap().room.clone();
        let offline = PcIdentity::generate().unwrap().0;
        let offline_id = mocap_link::crypto::device_id(&offline.public_key());
        {
            let mut s = f.pc.state.lock().unwrap();
            s.persist_secret = Arc::new(move |secret| {
                *writer.lock().unwrap() = Some(secret.clone());
                Ok(())
            });
            // A disconnected previously approved device must not receive the new secret.
            let mut approved = s.authority.approved().unwrap();
            approved.insert(
                offline_id,
                ApprovedDevice {
                    public_key: offline.public_key().to_vec(),
                    label: "offline".into(),
                },
            );
            s.authority.restore(approved).unwrap();
        }
        f.pc.revoke(offline_id, now()).unwrap();
        let control = f.outbound().await;
        assert_eq!(control.peer_id, "phone-test");
        let actions = f.device.handle(&control.bytes, now());
        let rotated = actions
            .into_iter()
            .find_map(|a| match a {
                Action::SignalingSecretRotated { resume } => Some(resume),
                _ => None,
            })
            .expect("remaining approved device receives a signed rotation");
        let secret = saved.lock().unwrap().clone().unwrap();
        assert_eq!(rotated.room, secret.room_id().unwrap());
        assert_ne!(rotated.room, old_room);
        assert!(f.raw_out.try_recv().is_err());
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
        assert!(!f.pc.pairing_state(now()).unwrap().pairing_open);
    }

    #[tokio::test]
    async fn secret_persistence_failure_fails_closed_before_rotation() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        f.pc.state.lock().unwrap().persist_secret = Arc::new(|_| Err(Error::Store));
        assert_eq!(f.pc.revoke(f.device_id, now()), Err(Error::Store));
        assert_eq!(f.pc.link_status().signaling, "failed");
        assert!(f.pc.open_invite(now()).is_err());
        assert!(f.raw_out.try_recv().is_err());
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
    }

    #[tokio::test]
    async fn new_secret_is_durable_before_approval_removal_and_failure_sends_nothing() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        let order = Arc::new(Mutex::new(Vec::new()));
        let saved = Arc::new(Mutex::new(None));
        {
            let mut s = f.pc.state.lock().unwrap();
            let writes = order.clone();
            let writer = saved.clone();
            s.persist_secret = Arc::new(move |secret| {
                writes.lock().unwrap().push("secret");
                *writer.lock().unwrap() = Some(secret.clone());
                Ok(())
            });
            let writes = order.clone();
            s.persist = Arc::new(move |_| {
                writes.lock().unwrap().push("approvals");
                Err(Error::Store)
            });
        }
        assert_eq!(f.pc.revoke(f.device_id, now()), Err(Error::Store));
        assert_eq!(*order.lock().unwrap(), ["secret", "approvals"]);
        let secret = saved.lock().unwrap().clone().unwrap();
        assert_ne!(secret.room_id().unwrap(), f.pc.state.lock().unwrap().room);
        assert_eq!(f.pc.link_status().signaling, "failed");
        assert!(f.raw_out.try_recv().is_err());
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
    }

    #[tokio::test]
    async fn stale_room_joined_cannot_release_rotation_barrier() {
        let f = Fixture::new(Arc::new(|_| Ok(()))).await;
        let mut s = f.pc.state.lock().unwrap();
        s.rotating = true;
        s.raw(
            RawEvent::Signaling {
                state: SignalingState::RoomJoined,
            },
            now(),
        );
        s.raw(
            RawEvent::PeerConnected {
                peer_id: "stale".into(),
            },
            now(),
        );
        assert!(s.rotating);
        assert!(!s.peers.contains_key("stale"));
        s.raw(RawEvent::RoomReinitialized, now());
        assert!(!s.rotating);
    }

    #[tokio::test]
    async fn duplicate_authenticated_device_gets_signed_close_on_old_session() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        let mut replacement = DeviceLink::resume(
            f.device_identity.clone(),
            f.resume.take().unwrap(),
            "phone-new".into(),
            "phone-a".into(),
        )
        .unwrap();
        f.raw_in
            .send(RawEvent::PeerConnected {
                peer_id: "phone-new".into(),
            })
            .await
            .unwrap();
        for action in replacement.start(now()).unwrap() {
            if let Action::Send { bytes, .. } = action {
                f.raw_in
                    .send(RawEvent::Message {
                        peer_id: "phone-new".into(),
                        delivery: None,
                        bytes: bytes.into(),
                    })
                    .await
                    .unwrap();
            }
        }
        let server = f.outbound().await;
        assert_eq!(server.peer_id, "phone-new");
        for action in replacement.handle(&server.bytes, now()) {
            if let Action::Send { bytes, .. } = action {
                f.raw_in
                    .send(RawEvent::Message {
                        peer_id: "phone-new".into(),
                        delivery: None,
                        bytes: bytes.into(),
                    })
                    .await
                    .unwrap();
            }
        }
        let accepted = f.outbound().await;
        assert_eq!(accepted.peer_id, "phone-new");
        assert!(
            replacement
                .handle(&accepted.bytes, now())
                .iter()
                .any(|a| matches!(a, Action::Accepted { .. }))
        );
        let closed = f.outbound().await;
        assert_eq!(closed.peer_id, "phone-test");
        assert!(
            f.device
                .handle(&closed.bytes, now())
                .iter()
                .any(|a| matches!(a, Action::Closed { .. }))
        );
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
        assert!(matches!(f.event().await, TransportEvent::Connected { .. }));
        assert_eq!(f.pc.state.lock().unwrap().peers.len(), 1);
    }

    #[tokio::test]
    async fn failed_persistence_never_accepts_and_pending_can_be_rejected() {
        let mut f = Fixture::new(Arc::new(|_| Err(Error::Store))).await;
        let pending = f.pending().await;
        assert_eq!(f.pc.approve(&pending.pending_id, now()), Err(Error::Store));
        assert!(f.events.try_recv().is_err());
        assert!(f.pc.pairing_state(now()).unwrap().devices.is_empty());
        f.pc.reject(&pending.pending_id, now()).unwrap();
        let raw = f.outbound().await;
        assert!(f.device.handle(&raw.bytes, now()).iter().any(|a| matches!(
            a,
            Action::Closed {
                reason: Error::Rejected
            }
        )));
        assert!(f.pc.pairing_state(now()).unwrap().pending.is_empty());
    }

    #[tokio::test]
    async fn unmapped_bytes_never_deliver_and_raw_channel_comes_from_transport() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        f.raw_in
            .send(RawEvent::Message {
                peer_id: "unmapped".into(),
                delivery: None,
                bytes: Bytes::from_static(b"protobuf"),
            })
            .await
            .unwrap();
        let raw = f
            .device
            .seal(mocap_link::Delivery::Reliable, b"private", now())
            .unwrap();
        f.submit(raw, Some(Delivery::Unreliable)).await;
        assert!(matches!(
            f.event().await,
            TransportEvent::Message { delivery:Delivery::Unreliable, payload, .. } if payload == Bytes::from_static(b"private")
        ));
        assert!(f.events.try_recv().is_err());
    }

    #[tokio::test]
    async fn pending_application_frame_is_rejected_and_raw_peers_are_bounded() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.pending().await;
        // A forged application frame cannot cross the pending authorization boundary.
        f.submit(vec![0x21, 0, 0, 0], None).await;
        for _ in 0..100 {
            if f.pc.pairing_state(now()).unwrap().pending.is_empty() {
                break;
            }
            tokio::task::yield_now().await;
        }
        assert!(f.events.try_recv().is_err());
        let mut state = f.pc.state.lock().unwrap();
        for i in 0..32 {
            state.raw(
                RawEvent::PeerConnected {
                    peer_id: format!("peer-{i}"),
                },
                now(),
            )
        }
        assert_eq!(state.peers.len(), MAX_PEERS);
    }

    #[tokio::test]
    async fn full_consumer_queue_defers_disconnect_without_losing_it() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        {
            let mut state = f.pc.state.lock().unwrap();
            let tx = state.events.as_ref().unwrap();
            for _ in 0..QUEUE {
                tx.try_send(TransportEvent::Message {
                    peer: PeerHandle(f.device_id),
                    delivery: Delivery::Unreliable,
                    payload: Bytes::new(),
                })
                .unwrap();
            }
            state.drop_peer("phone-test", "overflow-test");
            assert_eq!(state.disconnects.len(), 1);
        }
        for _ in 0..QUEUE {
            assert!(matches!(
                f.events.recv().await,
                Some(TransportEvent::Message { .. })
            ));
        }
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
    }

    #[tokio::test]
    async fn unreliable_output_pressure_drops_records_but_reliable_pressure_closes() {
        let mut f = Fixture::new(Arc::new(|_| Ok(()))).await;
        f.approve().await;
        let confirmed = f
            .device
            .seal(mocap_link::Delivery::Reliable, b"hello", now())
            .unwrap();
        f.submit(confirmed, None).await;
        assert!(matches!(f.event().await, TransportEvent::Message { .. }));
        for _ in 0..QUEUE + 8 {
            f.pc.send(
                PeerHandle(f.device_id),
                Delivery::Unreliable,
                Bytes::from_static(b"frame"),
            )
            .unwrap();
        }
        assert!(f.pc.pairing_state(now()).unwrap().devices[0].connected);
        assert!(f.events.try_recv().is_err());
        assert!(matches!(
            f.pc.send(
                PeerHandle(f.device_id),
                Delivery::Reliable,
                Bytes::from_static(b"control")
            ),
            Err(TransportError::QueueFull)
        ));
        assert!(matches!(
            f.event().await,
            TransportEvent::Disconnected { .. }
        ));
    }

    #[tokio::test]
    async fn slow_approval_rollback_failure_stops_every_session() {
        let writes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = writes.clone();
        let mut f = Fixture::new(Arc::new(move |_| {
            if count.fetch_add(1, std::sync::atomic::Ordering::SeqCst) == 0 {
                std::thread::sleep(Duration::from_secs(2));
                Ok(())
            } else {
                Err(Error::Store)
            }
        }))
        .await;
        let pending = f.pending().await;
        assert_eq!(
            f.pc.approve(&pending.pending_id, now() + 119),
            Err(Error::Store)
        );
        assert_eq!(writes.load(std::sync::atomic::Ordering::SeqCst), 2);
        assert_eq!(f.pc.link_status().signaling, "failed");
        assert!(f.pc.state.lock().unwrap().stopped);
        assert!(f.pc.open_invite(now()).is_err());
        assert!(f.pc.pairing_state(now()).unwrap().pending.is_empty());
        assert!(f.events.try_recv().is_err());
    }

    #[tokio::test]
    async fn invite_expiration_and_reconnect_rate_limit_are_bounded() {
        let f = Fixture::new(Arc::new(|_| Ok(()))).await;
        let at = now();
        assert!(!f.pc.pairing_state(at + 120).unwrap().pairing_open);
        assert!(f.pc.invite_url("https://example.com/", at + 120).is_err());
        let mut s = f.pc.state.lock().unwrap();
        for _ in 0..10 {
            s.raw(
                RawEvent::PeerConnected {
                    peer_id: "retry".into(),
                },
                at,
            );
            s.raw(
                RawEvent::PeerDisconnected {
                    peer_id: "retry".into(),
                },
                at,
            );
        }
        s.raw(
            RawEvent::PeerConnected {
                peer_id: "retry".into(),
            },
            at,
        );
        assert!(!s.peers.contains_key("retry"));
        assert!(s.attempts.len() <= 64);
    }
}
