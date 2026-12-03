use crate::{
    Delivery, Error, Invite, MAX_FRAME, MAX_PLAINTEXT, PcIdentity, ResumeRecord, SignalingSecret,
    crypto::{
        self, control_hash, device_id, hash, pair_mac, random, sas, transcript, verify, verify_mac,
    },
    invite::peer,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

/// Signed routing context. One link instance belongs to one actual transport peer.
#[derive(Clone, Debug)]
pub struct Context {
    pub room: String,
    pub pc_peer_id: String,
    pub device_peer_id: String,
}
impl Context {
    fn validate(&self) -> Result<(), Error> {
        if self.room.len() != 22 {
            return Err(Error::Invalid);
        }
        peer(&self.room)?;
        peer(&self.pc_peer_id)?;
        peer(&self.device_peer_id)
    }
}
/// Pair a new device, or authenticate an already approved device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    Pair,
    Resume,
}
/// Signed approval status, separate from protobuf application payloads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Accepted,
    Pending,
    Rejected,
}
impl Status {
    fn byte(self) -> u8 {
        match self {
            Self::Accepted => 0,
            Self::Pending => 1,
            Self::Rejected => 2,
        }
    }
}
/// Caller executes transport actions and renders pairing decisions locally.
pub enum Action {
    Send {
        delivery: Delivery,
        bytes: Vec<u8>,
    },
    Deliver(Vec<u8>),
    PairingPending {
        device_id: u64,
        sas: String,
        label: String,
    },
    Accepted {
        device_id: u64,
        resume: Option<ResumeRecord>,
    },
    SignalingSecretRotated {
        resume: ResumeRecord,
    },
    Closed {
        reason: Error,
    },
}
// Intentionally no Debug: Send/Deliver may contain secrets or joint coordinates.
/// Approved public identity, suitable for caller-protected local persistence.
#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ApprovedDevice {
    pub public_key: Vec<u8>,
    pub label: String,
}

struct LiveInvite {
    invite: Invite,
    failures: u8,
}
struct AuthorityState {
    invite: Option<LiveInvite>,
    approved: BTreeMap<u64, ApprovedDevice>,
}
/// Shared atomic invite and revocation registry. Share one instance across all peers.
#[derive(Clone)]
pub struct PcAuthority {
    inner: Arc<Mutex<AuthorityState>>,
}
impl Default for PcAuthority {
    fn default() -> Self {
        Self::new()
    }
}
impl PcAuthority {
    /// Create an empty registry. Restore approved devices before accepting resumes.
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(AuthorityState {
                invite: None,
                approved: BTreeMap::new(),
            })),
        }
    }
    /// Replace the sole open invitation. Clone only for displaying the QR locally.
    pub fn open(&self, invite: Invite) -> Result<(), Error> {
        self.inner.lock().map_err(|_| Error::Store)?.invite = Some(LiveInvite {
            invite,
            failures: 0,
        });
        Ok(())
    }
    /// Close pairing reception immediately.
    pub fn close_invite(&self) -> Result<(), Error> {
        self.inner.lock().map_err(|_| Error::Store)?.invite = None;
        Ok(())
    }
    /// Export public approvals. Never contains private keys or invite tokens.
    pub fn approved(&self) -> Result<BTreeMap<u64, ApprovedDevice>, Error> {
        Ok(self
            .inner
            .lock()
            .map_err(|_| Error::Store)?
            .approved
            .clone())
    }
    /// Restore validated public approvals, failing closed on malformed storage.
    pub fn restore(&self, devices: BTreeMap<u64, ApprovedDevice>) -> Result<(), Error> {
        if devices.len() > 256 {
            return Err(Error::Invalid);
        }
        for (id, d) in &devices {
            crypto::validate_public(&d.public_key)?;
            label(&d.label)?;
            if *id != device_id(&d.public_key) {
                return Err(Error::Invalid);
            }
        }
        self.inner.lock().map_err(|_| Error::Store)?.approved = devices;
        Ok(())
    }
    /// Revoke a device; every active link checks the shared registry on tick/send/receive.
    pub fn revoke(&self, id: u64) -> Result<(), Error> {
        self.inner
            .lock()
            .map_err(|_| Error::Store)?
            .approved
            .remove(&id);
        Ok(())
    }
    fn is_approved(&self, public: &[u8]) -> Result<bool, Error> {
        Ok(self
            .inner
            .lock()
            .map_err(|_| Error::Store)?
            .approved
            .get(&device_id(public))
            .is_some_and(|d| d.public_key == public))
    }
    fn consume(
        &self,
        context: &Context,
        pc_public: &[u8],
        th3: &[u8; 32],
        mac: &[u8],
        now: u64,
    ) -> Result<(), Error> {
        let mut state = self.inner.lock().map_err(|_| Error::Store)?;
        let live = state.invite.as_mut().ok_or(Error::Authentication)?;
        if now >= live.invite.expires_at
            || live.invite.expires_at > now.saturating_add(120)
            || live.failures >= 5
        {
            state.invite = None;
            return Err(Error::Authentication);
        }
        let valid = live.invite.room == context.room
            && live.invite.pc_peer_id == context.pc_peer_id
            && live.invite.pc_public_key == pc_public
            && verify_mac(&live.invite.token, th3, mac).is_ok();
        if valid {
            state.invite = None;
            Ok(())
        } else {
            live.failures += 1;
            if live.failures >= 5 {
                state.invite = None
            }
            Err(Error::Authentication)
        }
    }
    fn approve(&self, public: &[u8], label: String) -> Result<(), Error> {
        let mut state = self.inner.lock().map_err(|_| Error::Store)?;
        if state
            .approved
            .get(&device_id(public))
            .is_some_and(|d| d.public_key != public)
        {
            return Err(Error::Invalid);
        }
        if state.approved.len() >= 256 && !state.approved.contains_key(&device_id(public)) {
            return Err(Error::Invalid);
        }
        state.approved.insert(
            device_id(public),
            ApprovedDevice {
                public_key: public.to_vec(),
                label,
            },
        );
        Ok(())
    }
}
fn label(s: &str) -> Result<(), Error> {
    if s.len() > 32 || s.chars().any(|c| c <= '\u{1f}' || c == '\u{7f}') {
        Err(Error::Invalid)
    } else {
        Ok(())
    }
}
fn send(bytes: Vec<u8>) -> Action {
    Action::Send {
        delivery: Delivery::Reliable,
        bytes,
    }
}
fn finish_hash(th2: &[u8; 32], sig: &[u8]) -> [u8; 32] {
    hash(&[th2.as_slice(), sig].concat())
}
fn close_code(reason: Error) -> u8 {
    match reason {
        Error::Closed => 0,
        Error::Authentication => 2,
        Error::Expired => 3,
        Error::Revoked => 4,
        Error::Rejected => 5,
        _ => 1,
    }
}
fn parse_close(bytes: &[u8]) -> Result<Error, Error> {
    if bytes.len() != 1 {
        return Err(Error::Invalid);
    }
    match bytes[0] {
        0 => Ok(Error::Closed),
        1 => Ok(Error::Invalid),
        2 => Ok(Error::Authentication),
        3 => Ok(Error::Expired),
        4 => Ok(Error::Revoked),
        5 => Ok(Error::Rejected),
        _ => Err(Error::Invalid),
    }
}

struct Clock {
    last: u64,
    deadline: u64,
}
impl Clock {
    fn new(now: u64, lifetime: u64) -> Result<Self, Error> {
        if now > crate::MAX_TIME - 3600 {
            return Err(Error::Invalid);
        }
        Ok(Self {
            last: now,
            deadline: now.checked_add(lifetime).ok_or(Error::Invalid)?,
        })
    }
    fn check(&mut self, now: u64) -> Result<(), Error> {
        if now > crate::MAX_TIME - 3600 || now < self.last || now >= self.deadline {
            return Err(Error::Expired);
        }
        self.last = now;
        Ok(())
    }
    fn reset(&mut self, now: u64, lifetime: u64) -> Result<(), Error> {
        if now > crate::MAX_TIME - lifetime {
            return Err(Error::Invalid);
        }
        self.deadline = now.checked_add(lifetime).ok_or(Error::Invalid)?;
        Ok(())
    }
}
// Tag zero is invalid protobuf and unambiguously separates link controls.
const PREFIX: u8 = 0;
const VERSION: u8 = 2;
fn control(kind: u8, body: &[u8]) -> Vec<u8> {
    let mut out = vec![PREFIX, kind, VERSION];
    out.extend_from_slice(body);
    out
}
fn signed_control(
    identity: &PcIdentity,
    kind: u8,
    domain: &[u8],
    th3: &[u8; 32],
    body: &[u8],
) -> Result<Vec<u8>, Error> {
    let mut out = control(kind, body);
    out.extend_from_slice(&identity.sign(&control_hash(domain, th3, body))?);
    Ok(out)
}
fn close_action(identity: &PcIdentity, th3: Option<&[u8; 32]>, reason: Error) -> Option<Action> {
    signed_control(
        identity,
        0x22,
        b"tc-mocap close v2",
        th3?,
        &[close_code(reason)],
    )
    .ok()
    .map(send)
}
fn read_signed<'a>(
    bytes: &'a [u8],
    kind: u8,
    domain: &[u8],
    th3: &[u8; 32],
    public: &[u8],
    length: usize,
) -> Result<&'a [u8], Error> {
    if bytes.len() != length + 67 || bytes[..3] != [0, kind, 2] {
        return Err(Error::Invalid);
    }
    let body = &bytes[3..3 + length];
    verify(
        public,
        &control_hash(domain, th3, body),
        &bytes[3 + length..],
    )?;
    Ok(body)
}
fn app(bytes: &[u8]) -> Result<Vec<u8>, Error> {
    if bytes.len() > MAX_PLAINTEXT {
        return Err(Error::TooLarge);
    }
    if bytes.is_empty() || bytes[0] == 0 {
        return Err(Error::Invalid);
    }
    Ok(bytes.to_vec())
}
struct PcHandshake {
    purpose: Purpose,
    public: [u8; 65],
    label: String,
    th3: [u8; 32],
}
enum PcState {
    Hello,
    Finish(Box<PcHandshake>),
    Pending,
    Ready,
    Closed,
}
/// PC-side sans-I/O state machine. The transport supplies WebRTC encryption.
pub struct PcLink {
    identity: Arc<PcIdentity>,
    authority: PcAuthority,
    context: Context,
    state: PcState,
    clock: Clock,
    th3: Option<[u8; 32]>,
    device: Option<ApprovedDevice>,
    peer_confirmed: bool,
}
impl PcLink {
    /// Bind one handshake to an actual transport peer and shared authority.
    pub fn new(
        identity: Arc<PcIdentity>,
        authority: PcAuthority,
        context: Context,
        now: u64,
    ) -> Result<Self, Error> {
        context.validate()?;
        Ok(Self {
            identity,
            authority,
            context,
            state: PcState::Hello,
            clock: Clock::new(now, 10)?,
            th3: None,
            device: None,
            peer_confirmed: false,
        })
    }
    /// Receive bytes when mistlib does not report the delivery class.
    pub fn handle(&mut self, bytes: &[u8], now: u64) -> Vec<Action> {
        self.handle_on(Delivery::Reliable, bytes, now)
    }
    /// Receive a frame from this instance's authenticated transport peer.
    pub fn handle_on(&mut self, delivery: Delivery, bytes: &[u8], now: u64) -> Vec<Action> {
        if matches!(self.state, PcState::Closed) {
            return vec![];
        }
        match self.handle_inner(delivery, bytes, now) {
            Ok(a) => a,
            Err(e) => self.fail(e),
        }
    }
    fn check(&mut self, now: u64) -> Result<(), Error> {
        if matches!(self.state, PcState::Closed) {
            return Err(Error::Closed);
        }
        self.clock.check(now)?;
        if matches!(self.state, PcState::Ready)
            && !self
                .authority
                .is_approved(&self.device.as_ref().ok_or(Error::Invalid)?.public_key)?
        {
            return Err(Error::Revoked);
        }
        Ok(())
    }
    fn handle_inner(
        &mut self,
        delivery: Delivery,
        bytes: &[u8],
        now: u64,
    ) -> Result<Vec<Action>, Error> {
        self.check(now)?;
        if bytes.len() > MAX_FRAME {
            return Err(Error::TooLarge);
        }
        match &self.state {
            PcState::Hello => {
                if delivery != Delivery::Reliable
                    || bytes.len() < 102
                    || bytes[..3] != [0, 1, 2]
                    || bytes.len() != 102 + bytes[101] as usize
                {
                    return Err(Error::Invalid);
                }
                let purpose = match bytes[3] {
                    0 => Purpose::Pair,
                    1 => Purpose::Resume,
                    _ => return Err(Error::Invalid),
                };
                let mut public = [0; 65];
                public.copy_from_slice(&bytes[4..69]);
                crypto::validate_public(&public)?;
                let text = std::str::from_utf8(&bytes[102..])
                    .map_err(|_| Error::Invalid)?
                    .to_owned();
                label(&text)?;
                if purpose == Purpose::Resume && !self.authority.is_approved(&public)? {
                    return Err(Error::Authentication);
                }
                let mut server = control(2, &self.identity.public_key());
                server.extend_from_slice(&random::<32>()?);
                let th2 = transcript(
                    &self.context.room,
                    &self.context.pc_peer_id,
                    &self.context.device_peer_id,
                    bytes,
                    &server,
                );
                let sig = self.identity.sign(&th2)?;
                let th3 = finish_hash(&th2, &sig);
                server.extend_from_slice(&sig);
                self.state = PcState::Finish(Box::new(PcHandshake {
                    purpose,
                    public,
                    label: text,
                    th3,
                }));
                Ok(vec![send(server)])
            }
            PcState::Finish(_) => {
                let PcState::Finish(h) = std::mem::replace(&mut self.state, PcState::Closed) else {
                    return Err(Error::Invalid);
                };
                let length = if h.purpose == Purpose::Pair { 99 } else { 67 };
                if delivery != Delivery::Reliable
                    || bytes.len() != length
                    || bytes[..3] != [0, 3, 2]
                {
                    return Err(Error::Invalid);
                }
                verify(&h.public, &h.th3, &bytes[3..67])?;
                if h.purpose == Purpose::Pair {
                    self.authority.consume(
                        &self.context,
                        &self.identity.public_key(),
                        &h.th3,
                        &bytes[67..],
                        now,
                    )?;
                } else if !self.authority.is_approved(&h.public)? {
                    return Err(Error::Revoked);
                }
                self.th3 = Some(h.th3);
                self.device = Some(ApprovedDevice {
                    public_key: h.public.to_vec(),
                    label: h.label.clone(),
                });
                if h.purpose == Purpose::Pair {
                    self.state = PcState::Pending;
                    self.clock.reset(now, 120)?;
                    Ok(vec![
                        self.status(Status::Pending)?,
                        Action::PairingPending {
                            device_id: device_id(&h.public),
                            sas: sas(&h.th3),
                            label: h.label,
                        },
                    ])
                } else {
                    self.state = PcState::Ready;
                    self.clock.reset(now, 3600)?;
                    Ok(vec![
                        self.status(Status::Accepted)?,
                        Action::Accepted {
                            device_id: device_id(&h.public),
                            resume: None,
                        },
                    ])
                }
            }
            PcState::Pending | PcState::Ready => {
                if bytes.first() != Some(&0) {
                    if !matches!(self.state, PcState::Ready) {
                        return Err(Error::NotReady);
                    }
                    let plain = app(bytes)?;
                    self.peer_confirmed = true;
                    return Ok(vec![Action::Deliver(plain)]);
                }
                if delivery != Delivery::Reliable {
                    return Err(Error::Invalid);
                }
                let body = read_signed(
                    bytes,
                    0x22,
                    b"tc-mocap close v2",
                    self.th3.as_ref().ok_or(Error::Invalid)?,
                    &self.device.as_ref().ok_or(Error::Invalid)?.public_key,
                    1,
                )?;
                let reason = parse_close(body)?;
                Ok(self.fail(reason))
            }
            PcState::Closed => Err(Error::Closed),
        }
    }
    fn status(&self, status: Status) -> Result<Action, Error> {
        Ok(send(signed_control(
            &self.identity,
            0x20,
            b"tc-mocap status v2",
            self.th3.as_ref().ok_or(Error::NotReady)?,
            &[status.byte()],
        )?))
    }
    fn fail(&mut self, reason: Error) -> Vec<Action> {
        let mut out = vec![];
        if reason != Error::Closed
            && let Some(action) = close_action(&self.identity, self.th3.as_ref(), reason)
        {
            out.push(action);
        }
        self.state = PcState::Closed;
        self.th3 = None;
        out.push(Action::Closed { reason });
        out
    }
    /// Approve after SAS confirmation. Persist the public approval first.
    pub fn approve(&mut self, now: u64) -> Vec<Action> {
        match self.approve_inner(now) {
            Ok(a) => a,
            Err(e) => self.fail(e),
        }
    }
    fn approve_inner(&mut self, now: u64) -> Result<Vec<Action>, Error> {
        self.check(now)?;
        if !matches!(self.state, PcState::Pending) {
            return Err(Error::NotReady);
        }
        let device = self.device.as_ref().ok_or(Error::Invalid)?;
        self.authority
            .approve(&device.public_key, device.label.clone())?;
        let id = device_id(&device.public_key);
        self.state = PcState::Ready;
        self.clock.reset(now, 3600)?;
        Ok(vec![
            self.status(Status::Accepted)?,
            Action::Accepted {
                device_id: id,
                resume: None,
            },
        ])
    }
    /// Public identity to persist before approving.
    pub fn pending_device(&self) -> Option<(u64, ApprovedDevice)> {
        if matches!(self.state, PcState::Pending) {
            self.device.clone().map(|d| (device_id(&d.public_key), d))
        } else {
            None
        }
    }
    /// Notify the device of a rejected pairing using the pinned PC signature.
    pub fn reject(&mut self, now: u64) -> Vec<Action> {
        if let Err(e) = self.check(now) {
            return self.fail(e);
        }
        if !matches!(self.state, PcState::Pending) {
            return self.fail(Error::NotReady);
        }
        let mut out = self
            .status(Status::Rejected)
            .map(|a| vec![a])
            .unwrap_or_default();
        out.extend(self.fail(Error::Rejected));
        out
    }
    /// Pass an exact protobuf payload through after approval.
    pub fn seal(
        &mut self,
        delivery: Delivery,
        plaintext: &[u8],
        now: u64,
    ) -> Result<Vec<u8>, Error> {
        if let Err(e) = self.check(now) {
            self.fail(e);
            return Err(e);
        }
        if !matches!(self.state, PcState::Ready)
            || (delivery == Delivery::Unreliable && !self.peer_confirmed)
        {
            return Err(Error::NotReady);
        }
        app(plaintext)
    }
    /// Sign a new private signaling credential for an approved device.
    /// Caller persists it, delivers reliably, then rebuilds the transport room.
    pub fn rotate(&mut self, secret: &SignalingSecret, now: u64) -> Result<Vec<u8>, Error> {
        self.check(now)?;
        if !matches!(self.state, PcState::Ready) {
            return Err(Error::NotReady);
        }
        signed_control(
            &self.identity,
            0x23,
            b"tc-mocap rotate v2",
            self.th3.as_ref().ok_or(Error::NotReady)?,
            secret.expose(),
        )
    }
    /// Check deadlines and revocation while idle.
    pub fn tick(&mut self, now: u64) -> Vec<Action> {
        if matches!(self.state, PcState::Closed) {
            return vec![];
        }
        match self.check(now) {
            Ok(()) => vec![],
            Err(e) => self.fail(e),
        }
    }
    /// Send a signed close bound to this handshake.
    pub fn close(&mut self, now: u64) -> Vec<Action> {
        if matches!(self.state, PcState::Closed) {
            return vec![];
        }
        if let Err(e) = self.check(now) {
            return self.fail(e);
        }
        let mut out = vec![];
        if let Some(action) = close_action(&self.identity, self.th3.as_ref(), Error::Closed) {
            out.push(action);
        }
        out.extend(self.fail(Error::Closed));
        out
    }
}

enum DeviceState {
    New,
    Server(Vec<u8>),
    Status,
    Pending,
    Ready,
    Closed,
}
/// Device reference implementation, interoperable with the WebCrypto PWA.
pub struct DeviceLink {
    identity: Arc<PcIdentity>,
    context: Context,
    pc_public: [u8; 65],
    invite: Option<Invite>,
    secret: SignalingSecret,
    purpose: Purpose,
    label: String,
    state: DeviceState,
    clock: Option<Clock>,
    th3: Option<[u8; 32]>,
    sas: Option<String>,
    rotated: bool,
}
impl DeviceLink {
    /// Pair with the exact identity and private credential scanned from the QR.
    pub fn pair(
        identity: Arc<PcIdentity>,
        invite: Invite,
        device_peer_id: String,
        label_text: String,
    ) -> Result<Self, Error> {
        let context = Context {
            room: invite.room.clone(),
            pc_peer_id: invite.pc_peer_id.clone(),
            device_peer_id,
        };
        context.validate()?;
        label(&label_text)?;
        Ok(Self {
            identity,
            context,
            pc_public: invite.pc_public_key,
            secret: invite.signaling_secret.clone(),
            invite: Some(invite),
            purpose: Purpose::Pair,
            label: label_text,
            state: DeviceState::New,
            clock: None,
            th3: None,
            sas: None,
            rotated: false,
        })
    }
    /// Resume with an owner-only private routing record and pinned PC identity.
    pub fn resume(
        identity: Arc<PcIdentity>,
        record: ResumeRecord,
        device_peer_id: String,
        label_text: String,
    ) -> Result<Self, Error> {
        let (room, pc_public) = record.validate(&identity.public_key())?;
        let secret = record.secret()?;
        let context = Context {
            room,
            pc_peer_id: record.pc_peer_id,
            device_peer_id,
        };
        context.validate()?;
        label(&label_text)?;
        Ok(Self {
            identity,
            context,
            pc_public,
            secret,
            invite: None,
            purpose: Purpose::Resume,
            label: label_text,
            state: DeviceState::New,
            clock: None,
            th3: None,
            sas: None,
            rotated: false,
        })
    }
    /// Start a fresh signed challenge-response handshake.
    pub fn start(&mut self, now: u64) -> Result<Vec<Action>, Error> {
        if !matches!(self.state, DeviceState::New) {
            return Err(Error::NotReady);
        }
        if self
            .invite
            .as_ref()
            .is_some_and(|i| now >= i.expires_at || i.expires_at > now.saturating_add(120))
        {
            self.fail(Error::Expired);
            return Err(Error::Expired);
        }
        let mut hello = control(1, &[if self.purpose == Purpose::Pair { 0 } else { 1 }]);
        hello.extend_from_slice(&self.identity.public_key());
        hello.extend_from_slice(&random::<32>()?);
        hello.push(self.label.len() as u8);
        hello.extend_from_slice(self.label.as_bytes());
        self.clock = Some(Clock::new(now, 10)?);
        self.state = DeviceState::Server(hello.clone());
        Ok(vec![send(hello)])
    }
    /// Receive bytes without a transport delivery report.
    pub fn handle(&mut self, bytes: &[u8], now: u64) -> Vec<Action> {
        self.handle_on(Delivery::Reliable, bytes, now)
    }
    /// Receive a frame from the intended PC transport peer.
    pub fn handle_on(&mut self, delivery: Delivery, bytes: &[u8], now: u64) -> Vec<Action> {
        if matches!(self.state, DeviceState::Closed) {
            return vec![];
        }
        match self.handle_inner(delivery, bytes, now) {
            Ok(a) => a,
            Err(e) => self.fail(e),
        }
    }
    fn check(&mut self, now: u64) -> Result<(), Error> {
        if matches!(self.state, DeviceState::Closed) {
            return Err(Error::Closed);
        }
        self.clock.as_mut().ok_or(Error::NotReady)?.check(now)
    }
    fn resume_record(&self) -> Result<ResumeRecord, Error> {
        ResumeRecord::new(
            &self.secret,
            self.context.pc_peer_id.clone(),
            self.pc_public,
            &self.identity.public_key(),
        )
    }
    fn handle_inner(
        &mut self,
        delivery: Delivery,
        bytes: &[u8],
        now: u64,
    ) -> Result<Vec<Action>, Error> {
        self.check(now)?;
        if bytes.len() > MAX_FRAME {
            return Err(Error::TooLarge);
        }
        if let DeviceState::Server(hello) = &self.state {
            if delivery != Delivery::Reliable || bytes.len() != 164 || bytes[..3] != [0, 2, 2] {
                return Err(Error::Invalid);
            }
            if bytes[3..68] != self.pc_public {
                return Err(Error::Authentication);
            }
            let th2 = transcript(
                &self.context.room,
                &self.context.pc_peer_id,
                &self.context.device_peer_id,
                hello,
                &bytes[..100],
            );
            verify(&self.pc_public, &th2, &bytes[100..])?;
            let th3 = finish_hash(&th2, &bytes[100..]);
            self.th3 = Some(th3);
            self.sas = Some(sas(&th3));
            let mut finish = control(3, &self.identity.sign(&th3)?);
            if let Some(invite) = self.invite.take() {
                finish.extend_from_slice(&pair_mac(&invite.token, &th3));
            }
            self.state = DeviceState::Status;
            return Ok(vec![send(finish)]);
        }
        if !matches!(
            self.state,
            DeviceState::Status | DeviceState::Pending | DeviceState::Ready
        ) {
            return Err(Error::Invalid);
        }
        if bytes.first() != Some(&0) {
            if !matches!(self.state, DeviceState::Ready) || self.rotated {
                return Err(Error::NotReady);
            }
            return Ok(vec![Action::Deliver(app(bytes)?)]);
        }
        if delivery != Delivery::Reliable || bytes.len() < 3 || bytes[2] != 2 {
            return Err(Error::Invalid);
        }
        let th3 = self.th3.as_ref().ok_or(Error::Invalid)?;
        match bytes[1] {
            0x20 => {
                if matches!(self.state, DeviceState::Ready) {
                    return Err(Error::Invalid);
                }
                let body =
                    read_signed(bytes, 0x20, b"tc-mocap status v2", th3, &self.pc_public, 1)?;
                match body[0] {
                    0 if self.purpose == Purpose::Resume
                        || matches!(self.state, DeviceState::Pending) =>
                    {
                        self.state = DeviceState::Ready;
                        self.clock
                            .as_mut()
                            .ok_or(Error::Invalid)?
                            .reset(now, 3600)?;
                        Ok(vec![Action::Accepted {
                            device_id: device_id(&self.identity.public_key()),
                            resume: Some(self.resume_record()?),
                        }])
                    }
                    1 if matches!(self.state, DeviceState::Status)
                        && self.purpose == Purpose::Pair =>
                    {
                        self.state = DeviceState::Pending;
                        self.clock.as_mut().ok_or(Error::Invalid)?.reset(now, 120)?;
                        Ok(vec![Action::PairingPending {
                            device_id: device_id(&self.identity.public_key()),
                            sas: self.sas.clone().ok_or(Error::Invalid)?,
                            label: self.label.clone(),
                        }])
                    }
                    2 => Ok(self.fail(Error::Rejected)),
                    _ => Err(Error::Invalid),
                }
            }
            0x22 => {
                let body = read_signed(bytes, 0x22, b"tc-mocap close v2", th3, &self.pc_public, 1)?;
                let reason = parse_close(body)?;
                Ok(self.fail(reason))
            }
            0x23 if matches!(self.state, DeviceState::Ready) && !self.rotated => {
                let body =
                    read_signed(bytes, 0x23, b"tc-mocap rotate v2", th3, &self.pc_public, 32)?;
                let mut secret = [0; 32];
                secret.copy_from_slice(body);
                self.secret = SignalingSecret::from_bytes(secret);
                self.rotated = true;
                Ok(vec![Action::SignalingSecretRotated {
                    resume: self.resume_record()?,
                }])
            }
            _ => Err(Error::Invalid),
        }
    }
    fn fail(&mut self, reason: Error) -> Vec<Action> {
        let mut out = vec![];
        if reason != Error::Closed
            && let Some(action) = close_action(&self.identity, self.th3.as_ref(), reason)
        {
            out.push(action);
        }
        self.state = DeviceState::Closed;
        self.th3 = None;
        self.invite = None;
        out.push(Action::Closed { reason });
        out
    }
    /// Pass exact protobuf bytes through after signed acceptance.
    pub fn seal(
        &mut self,
        _delivery: Delivery,
        plaintext: &[u8],
        now: u64,
    ) -> Result<Vec<u8>, Error> {
        if let Err(e) = self.check(now) {
            self.fail(e);
            return Err(e);
        }
        if !matches!(self.state, DeviceState::Ready) || self.rotated {
            return Err(Error::NotReady);
        }
        app(plaintext)
    }
    /// Check deadlines without reading a system clock.
    pub fn tick(&mut self, now: u64) -> Vec<Action> {
        if matches!(self.state, DeviceState::Closed) {
            return vec![];
        }
        match self.check(now) {
            Ok(()) => vec![],
            Err(e) => self.fail(e),
        }
    }
    /// Send a signed close bound to this handshake.
    pub fn close(&mut self, now: u64) -> Vec<Action> {
        if matches!(self.state, DeviceState::Closed) {
            return vec![];
        }
        if let Err(e) = self.check(now) {
            return self.fail(e);
        }
        let mut out = vec![];
        if let Some(action) = close_action(&self.identity, self.th3.as_ref(), Error::Closed) {
            out.push(action);
        }
        out.extend(self.fail(Error::Closed));
        out
    }
}
