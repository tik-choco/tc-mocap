//! Loopback datagram protocol between the desktop app and the SteamVR driver.
//!
//! One UDP datagram carries one message. All integers and floats are little-endian.
//! Poses use the internal frame, which equals the SteamVR tracking frame: metres,
//! right-handed, +X right, +Y up, +Z back. Rotations are unit quaternions `[x, y, z, w]`.
//!
//! ```text
//! header (20 B): magic "TCVR" | version u16 | kind u8 | entry count u8 | session u64 | seq u32
//! kind 1 TrackerFrame (app -> driver): header | entries
//! kind 2 DeviceFrame (driver -> app):  header | ack_session u64 | driver_version u32
//!                                      | driver_time_ns u64 | entries
//! entry (32 B): slot u8 | valid u8 | quality u8 | reserved u8 (0) | position f32x3 | rotation f32x4
//! ```
//!
//! Tracker slots are `0..=7` ([`TrackerSlot`]). In a DeviceFrame, slots `0..=2` are VR
//! devices ([`DeviceSlot`]) and `16 + tracker slot` echoes how SteamVR reports the
//! driver's own trackers. Invalid entries carry zero position and identity rotation.

use std::fmt;

pub const MAGIC: [u8; 4] = *b"TCVR";
pub const VERSION: u16 = 1;
pub const HEADER_LEN: usize = 20;
pub const ENTRY_LEN: usize = 32;
pub const DEVICE_EXTRA_LEN: usize = 20;
pub const MAX_ENTRIES: usize = 16;
pub const MAX_DATAGRAM: usize = HEADER_LEN + DEVICE_EXTRA_LEN + MAX_ENTRIES * ENTRY_LEN;
/// Absolute coordinate bound in metres; larger values are rejected as corrupt.
pub const MAX_ABS_POSITION_M: f32 = 100.0;
/// Default UDP port the driver listens on (127.0.0.1).
pub const DEFAULT_DRIVER_PORT: u16 = 39570;
/// Default UDP port the desktop app listens on (127.0.0.1).
pub const DEFAULT_APP_PORT: u16 = 39571;
const ECHO_BASE: u8 = 16;
const KIND_TRACKER: u8 = 1;
const KIND_DEVICE: u8 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum TrackerSlot {
    Hip = 0,
    LeftFoot = 1,
    RightFoot = 2,
    Chest = 3,
    LeftKnee = 4,
    RightKnee = 5,
    LeftElbow = 6,
    RightElbow = 7,
}

impl TrackerSlot {
    pub const ALL: [Self; 8] = [
        Self::Hip,
        Self::LeftFoot,
        Self::RightFoot,
        Self::Chest,
        Self::LeftKnee,
        Self::RightKnee,
        Self::LeftElbow,
        Self::RightElbow,
    ];
    pub fn from_u8(v: u8) -> Option<Self> {
        Self::ALL.get(usize::from(v)).copied()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum DeviceSlot {
    Head = 0,
    LeftHand = 1,
    RightHand = 2,
}

impl DeviceSlot {
    pub const ALL: [Self; 3] = [Self::Head, Self::LeftHand, Self::RightHand];
    pub fn from_u8(v: u8) -> Option<Self> {
        Self::ALL.get(usize::from(v)).copied()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Quality {
    #[default]
    Lost = 0,
    Degraded = 1,
    Good = 2,
}

impl Quality {
    fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Lost),
            1 => Some(Self::Degraded),
            2 => Some(Self::Good),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub position: [f32; 3],
    /// `[x, y, z, w]`.
    pub rotation: [f32; 4],
}

impl Pose {
    pub const IDENTITY: Self = Self {
        position: [0.0; 3],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
}

/// `pose == None` means "not valid now" (lost, disconnected, out of range).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Entry<S> {
    pub slot: S,
    pub quality: Quality,
    pub pose: Option<Pose>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrackerFrame {
    pub session: u64,
    pub seq: u32,
    pub trackers: Vec<Entry<TrackerSlot>>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DeviceFrame {
    pub session: u64,
    pub seq: u32,
    /// Session of the last accepted TrackerFrame, 0 if none.
    pub ack_session: u64,
    pub driver_version: u32,
    /// Driver-local monotonic time; not comparable with the app's clock.
    pub driver_time_ns: u64,
    pub devices: Vec<Entry<DeviceSlot>>,
    pub echoes: Vec<Entry<TrackerSlot>>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    Tracker(TrackerFrame),
    Device(DeviceFrame),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Length,
    Magic,
    Version,
    Kind,
    TooManyEntries,
    Slot,
    DuplicateSlot,
    Quality,
    Reserved,
    NonFinite,
    PositionRange,
    RotationNorm,
    InvalidEntryPayload,
    ZeroSession,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "steamvr-link: {self:?}")
    }
}

impl std::error::Error for Error {}

fn check_pose(p: &Pose) -> Result<(), Error> {
    if p.position.iter().chain(&p.rotation).any(|v| !v.is_finite()) {
        return Err(Error::NonFinite);
    }
    if p.position.iter().any(|v| v.abs() > MAX_ABS_POSITION_M) {
        return Err(Error::PositionRange);
    }
    let n2: f32 = p.rotation.iter().map(|v| v * v).sum();
    if !(0.98..=1.02).contains(&n2) {
        return Err(Error::RotationNorm);
    }
    Ok(())
}

fn put_header(out: &mut Vec<u8>, kind: u8, count: usize, session: u64, seq: u32) {
    out.extend_from_slice(&MAGIC);
    out.extend_from_slice(&VERSION.to_le_bytes());
    out.push(kind);
    out.push(count as u8);
    out.extend_from_slice(&session.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
}

fn put_entry(out: &mut Vec<u8>, slot: u8, quality: Quality, pose: Option<Pose>) {
    let p = pose.unwrap_or(Pose::IDENTITY);
    out.extend_from_slice(&[slot, u8::from(pose.is_some()), quality as u8, 0]);
    for v in p.position.iter().chain(&p.rotation) {
        out.extend_from_slice(&v.to_le_bytes());
    }
}

/// Encode into `out` (cleared first). Fails on values the decoder would reject.
pub fn encode(message: &Message, out: &mut Vec<u8>) -> Result<(), Error> {
    out.clear();
    match message {
        Message::Tracker(f) => {
            validate_entries(f.trackers.iter().map(|e| (e.slot as u8, e.pose)))?;
            if f.session == 0 {
                return Err(Error::ZeroSession);
            }
            put_header(out, KIND_TRACKER, f.trackers.len(), f.session, f.seq);
            for e in &f.trackers {
                put_entry(out, e.slot as u8, e.quality, e.pose);
            }
        }
        Message::Device(f) => {
            let all = f
                .devices
                .iter()
                .map(|e| (e.slot as u8, e.pose))
                .chain(f.echoes.iter().map(|e| (ECHO_BASE + e.slot as u8, e.pose)));
            validate_entries(all)?;
            if f.session == 0 {
                return Err(Error::ZeroSession);
            }
            let count = f.devices.len() + f.echoes.len();
            put_header(out, KIND_DEVICE, count, f.session, f.seq);
            out.extend_from_slice(&f.ack_session.to_le_bytes());
            out.extend_from_slice(&f.driver_version.to_le_bytes());
            out.extend_from_slice(&f.driver_time_ns.to_le_bytes());
            for e in &f.devices {
                put_entry(out, e.slot as u8, e.quality, e.pose);
            }
            for e in &f.echoes {
                put_entry(out, ECHO_BASE + e.slot as u8, e.quality, e.pose);
            }
        }
    }
    Ok(())
}

fn validate_entries(entries: impl Iterator<Item = (u8, Option<Pose>)>) -> Result<(), Error> {
    let mut seen = 0u32;
    let mut count = 0;
    for (slot, pose) in entries {
        count += 1;
        if count > MAX_ENTRIES {
            return Err(Error::TooManyEntries);
        }
        let bit = 1u32 << slot;
        if seen & bit != 0 {
            return Err(Error::DuplicateSlot);
        }
        seen |= bit;
        if let Some(p) = &pose {
            check_pose(p)?;
        }
    }
    Ok(())
}

fn u16_at(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}
fn u32_at(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
fn u64_at(b: &[u8], i: usize) -> u64 {
    u64::from_le_bytes(b[i..i + 8].try_into().unwrap())
}
fn f32_at(b: &[u8], i: usize) -> f32 {
    f32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}

fn read_entry(b: &[u8]) -> Result<(u8, Quality, Option<Pose>), Error> {
    let quality = Quality::from_u8(b[2]).ok_or(Error::Quality)?;
    if b[3] != 0 {
        return Err(Error::Reserved);
    }
    let mut v = [0f32; 7];
    for (i, x) in v.iter_mut().enumerate() {
        *x = f32_at(b, 4 + i * 4);
    }
    let pose = Pose {
        position: [v[0], v[1], v[2]],
        rotation: [v[3], v[4], v[5], v[6]],
    };
    match b[1] {
        0 if pose == Pose::IDENTITY => Ok((b[0], quality, None)),
        0 => Err(Error::InvalidEntryPayload),
        1 => {
            check_pose(&pose)?;
            Ok((b[0], quality, Some(pose)))
        }
        _ => Err(Error::Reserved),
    }
}

pub fn decode(b: &[u8]) -> Result<Message, Error> {
    if b.len() < HEADER_LEN || b.len() > MAX_DATAGRAM {
        return Err(Error::Length);
    }
    if b[0..4] != MAGIC {
        return Err(Error::Magic);
    }
    if u16_at(b, 4) != VERSION {
        return Err(Error::Version);
    }
    let kind = b[6];
    let count = usize::from(b[7]);
    if count > MAX_ENTRIES {
        return Err(Error::TooManyEntries);
    }
    let session = u64_at(b, 8);
    let seq = u32_at(b, 16);
    if session == 0 {
        return Err(Error::ZeroSession);
    }
    let extra = match kind {
        KIND_TRACKER => 0,
        KIND_DEVICE => DEVICE_EXTRA_LEN,
        _ => return Err(Error::Kind),
    };
    if b.len() != HEADER_LEN + extra + count * ENTRY_LEN {
        return Err(Error::Length);
    }
    let body = &b[HEADER_LEN + extra..];
    let mut seen = 0u32;
    let mut entries = Vec::with_capacity(count);
    for chunk in body.chunks_exact(ENTRY_LEN) {
        let (slot, quality, pose) = read_entry(chunk)?;
        if slot >= 32 {
            return Err(Error::Slot);
        }
        if seen & (1 << slot) != 0 {
            return Err(Error::DuplicateSlot);
        }
        seen |= 1 << slot;
        entries.push((slot, quality, pose));
    }
    if kind == KIND_TRACKER {
        let trackers = entries
            .into_iter()
            .map(|(slot, quality, pose)| {
                Ok(Entry {
                    slot: TrackerSlot::from_u8(slot).ok_or(Error::Slot)?,
                    quality,
                    pose,
                })
            })
            .collect::<Result<_, Error>>()?;
        return Ok(Message::Tracker(TrackerFrame {
            session,
            seq,
            trackers,
        }));
    }
    let mut devices = Vec::new();
    let mut echoes = Vec::new();
    for (slot, quality, pose) in entries {
        if let Some(slot) = DeviceSlot::from_u8(slot) {
            devices.push(Entry {
                slot,
                quality,
                pose,
            });
        } else if let Some(slot) = slot.checked_sub(ECHO_BASE).and_then(TrackerSlot::from_u8) {
            echoes.push(Entry {
                slot,
                quality,
                pose,
            });
        } else {
            return Err(Error::Slot);
        }
    }
    Ok(Message::Device(DeviceFrame {
        session,
        seq,
        ack_session: u64_at(b, HEADER_LEN),
        driver_version: u32_at(b, HEADER_LEN + 8),
        driver_time_ns: u64_at(b, HEADER_LEN + 12),
        devices,
        echoes,
    }))
}

/// Accepts strictly newer sequence numbers per sender session (wrapping compare).
/// A new session id resets the guard (sender restarted).
#[derive(Debug, Default, Clone)]
pub struct SequenceGuard {
    last: Option<(u64, u32)>,
}

impl SequenceGuard {
    pub fn accept(&mut self, session: u64, seq: u32) -> bool {
        match self.last {
            Some((s, last)) if s == session => {
                let d = seq.wrapping_sub(last);
                if d == 0 || d > u32::MAX / 2 {
                    return false;
                }
            }
            _ => {}
        }
        self.last = Some((session, seq));
        true
    }
    pub fn session(&self) -> Option<u64> {
        self.last.map(|(s, _)| s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(x: f32) -> Pose {
        let h = std::f32::consts::FRAC_1_SQRT_2;
        Pose {
            position: [x, 1.0, -0.5],
            rotation: [0.0, -h, 0.0, h],
        }
    }

    fn tracker() -> Message {
        Message::Tracker(TrackerFrame {
            session: 7,
            seq: 3,
            trackers: vec![
                Entry {
                    slot: TrackerSlot::Hip,
                    quality: Quality::Good,
                    pose: Some(pose(0.1)),
                },
                Entry {
                    slot: TrackerSlot::LeftFoot,
                    quality: Quality::Lost,
                    pose: None,
                },
            ],
        })
    }

    fn device() -> Message {
        Message::Device(DeviceFrame {
            session: 9,
            seq: u32::MAX,
            ack_session: 7,
            driver_version: 1,
            driver_time_ns: 123_456_789,
            devices: vec![
                Entry {
                    slot: DeviceSlot::Head,
                    quality: Quality::Good,
                    pose: Some(pose(0.0)),
                },
                Entry {
                    slot: DeviceSlot::RightHand,
                    quality: Quality::Degraded,
                    pose: Some(pose(0.3)),
                },
            ],
            echoes: vec![Entry {
                slot: TrackerSlot::Hip,
                quality: Quality::Good,
                pose: Some(pose(0.1)),
            }],
        })
    }

    #[test]
    fn round_trips_both_kinds_with_exact_lengths() {
        let mut buf = Vec::new();
        for (m, len) in [
            (tracker(), HEADER_LEN + 2 * ENTRY_LEN),
            (device(), HEADER_LEN + DEVICE_EXTRA_LEN + 3 * ENTRY_LEN),
        ] {
            encode(&m, &mut buf).unwrap();
            assert_eq!(buf.len(), len);
            assert_eq!(decode(&buf).unwrap(), m);
        }
    }

    #[test]
    fn wire_layout_is_little_endian_and_stable() {
        let mut buf = Vec::new();
        encode(&tracker(), &mut buf).unwrap();
        assert_eq!(&buf[..8], b"TCVR\x01\x00\x01\x02");
        assert_eq!(&buf[8..16], &7u64.to_le_bytes());
        assert_eq!(&buf[16..20], &3u32.to_le_bytes());
        assert_eq!(&buf[20..24], &[0, 1, 2, 0]);
        assert_eq!(&buf[24..28], &0.1f32.to_le_bytes());
        // Invalid entry: zero position, identity rotation.
        assert_eq!(&buf[52..56], &[1, 0, 0, 0]);
        assert_eq!(&buf[80..84], &1.0f32.to_le_bytes());
    }

    #[test]
    fn rejects_malformed_datagrams() {
        let mut good = Vec::new();
        encode(&tracker(), &mut good).unwrap();
        let mutate = |i: usize, v: u8| {
            let mut b = good.clone();
            b[i] = v;
            decode(&b)
        };
        assert_eq!(decode(&good[..HEADER_LEN - 1]), Err(Error::Length));
        assert_eq!(decode(&good[..good.len() - 1]), Err(Error::Length));
        assert_eq!(mutate(0, b'X'), Err(Error::Magic));
        assert_eq!(mutate(4, 2), Err(Error::Version));
        assert_eq!(mutate(6, 9), Err(Error::Kind));
        assert_eq!(mutate(7, 17), Err(Error::TooManyEntries));
        assert_eq!(mutate(20, 8), Err(Error::Slot));
        assert_eq!(mutate(52, 0), Err(Error::DuplicateSlot));
        assert_eq!(mutate(22, 3), Err(Error::Quality));
        assert_eq!(mutate(23, 1), Err(Error::Reserved));
        assert_eq!(mutate(21, 2), Err(Error::Reserved));
        assert_eq!(mutate(56, 1), Err(Error::InvalidEntryPayload));
        let mut zero = good.clone();
        zero[8..16].fill(0);
        assert_eq!(decode(&zero), Err(Error::ZeroSession));
        let mut big = good.clone();
        big.resize(MAX_DATAGRAM + 1, 0);
        assert_eq!(decode(&big), Err(Error::Length));
    }

    #[test]
    fn rejects_non_finite_out_of_range_and_unnormalised_poses() {
        let mut good = Vec::new();
        encode(&tracker(), &mut good).unwrap();
        let with_f32 = |at: usize, v: f32| {
            let mut b = good.clone();
            b[at..at + 4].copy_from_slice(&v.to_le_bytes());
            decode(&b)
        };
        assert_eq!(with_f32(24, f32::NAN), Err(Error::NonFinite));
        assert_eq!(with_f32(28, f32::INFINITY), Err(Error::NonFinite));
        assert_eq!(with_f32(24, 100.5), Err(Error::PositionRange));
        assert_eq!(with_f32(48, 0.5), Err(Error::RotationNorm));
        let mut bad = pose(0.0);
        bad.rotation = [0.0; 4];
        let m = Message::Tracker(TrackerFrame {
            session: 1,
            seq: 1,
            trackers: vec![Entry {
                slot: TrackerSlot::Hip,
                quality: Quality::Good,
                pose: Some(bad),
            }],
        });
        assert_eq!(encode(&m, &mut Vec::new()), Err(Error::RotationNorm));
    }

    #[test]
    fn encoder_rejects_duplicates_overflow_and_zero_session() {
        let e = |slot| Entry {
            slot,
            quality: Quality::Good,
            pose: None,
        };
        let dup = Message::Tracker(TrackerFrame {
            session: 1,
            seq: 0,
            trackers: vec![e(TrackerSlot::Hip), e(TrackerSlot::Hip)],
        });
        assert_eq!(encode(&dup, &mut Vec::new()), Err(Error::DuplicateSlot));
        let zero = Message::Tracker(TrackerFrame {
            session: 0,
            seq: 0,
            trackers: vec![],
        });
        assert_eq!(encode(&zero, &mut Vec::new()), Err(Error::ZeroSession));
        let mut full = DeviceFrame {
            session: 1,
            seq: 0,
            ack_session: 0,
            driver_version: 1,
            driver_time_ns: 0,
            devices: DeviceSlot::ALL
                .iter()
                .map(|&slot| Entry {
                    slot,
                    quality: Quality::Lost,
                    pose: None,
                })
                .collect(),
            echoes: TrackerSlot::ALL.iter().map(|&s| e(s)).collect(),
        };
        let mut buf = Vec::new();
        encode(&Message::Device(full.clone()), &mut buf).unwrap();
        assert!(buf.len() <= MAX_DATAGRAM);
        assert_eq!(decode(&buf).unwrap(), Message::Device(full.clone()));
        full.echoes.push(e(TrackerSlot::Hip));
        assert_eq!(
            encode(&Message::Device(full), &mut Vec::new()),
            Err(Error::DuplicateSlot)
        );
    }

    #[test]
    fn sequence_guard_orders_per_session_and_resets_on_restart() {
        let mut g = SequenceGuard::default();
        assert!(g.accept(1, u32::MAX - 1));
        assert!(g.accept(1, u32::MAX));
        assert!(g.accept(1, 0)); // wrap
        assert!(!g.accept(1, 0)); // duplicate
        assert!(!g.accept(1, u32::MAX)); // old
        assert!(g.accept(2, 5)); // new session
        assert_eq!(g.session(), Some(2));
        assert!(!g.accept(2, 4));
    }
}
