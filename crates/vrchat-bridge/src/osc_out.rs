//! Nonblocking tracker bundle output with explicit destination scope.

use crate::{AddressPolicy, BridgeError, OscTarget, coords, network::local_ip};
use mocap_core::{HostTime, TrackerPose, TrackerRole, TrackerSink, TrackingQuality};
use rosc::{OscBundle, OscMessage, OscPacket, OscTime, OscType};
use std::collections::{BTreeMap, BTreeSet};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

const ROLES: [TrackerRole; 8] = [
    TrackerRole::Hip,
    TrackerRole::LeftFoot,
    TrackerRole::RightFoot,
    TrackerRole::Chest,
    TrackerRole::LeftKnee,
    TrackerRole::RightKnee,
    TrackerRole::LeftElbow,
    TrackerRole::RightElbow,
];

/// Handling of a lost position or rotation, without indefinite pose holding.
#[derive(Clone, Copy, Default)]
pub enum LostPolicy {
    /// Omit lost trackers and continue sending the remaining trackers.
    #[default]
    SkipLost,
    /// Suppress the entire output batch when any tracker is lost.
    StopBatch,
}

/// Output rate and tracker slot overrides.
#[derive(Clone)]
pub struct OutputConfig {
    /// Maximum send frequency (default 60 Hz).
    pub rate_hz: u16,
    /// Overrides; the complete effective map must be a permutation of 1..=8.
    pub tracker_ids: BTreeMap<TrackerRole, u8>,
    /// Action when position or rotation quality is Lost.
    pub lost_policy: LostPolicy,
}

impl Default for OutputConfig {
    fn default() -> Self {
        Self {
            rate_hz: 60,
            tracker_ids: BTreeMap::new(),
            lost_policy: LostPolicy::default(),
        }
    }
}

impl OutputConfig {
    fn id(&self, role: TrackerRole) -> u8 {
        self.tracker_ids
            .get(&role)
            .copied()
            .unwrap_or_else(|| role.default_osc_id())
    }

    fn validate(&self) -> Result<(), BridgeError> {
        let ids: BTreeSet<_> = ROLES.iter().map(|r| self.id(*r)).collect();
        if self.rate_hz == 0
            || self.rate_hz > 1000
            || ids.len() != 8
            || ids.iter().any(|id| !(1..=8).contains(id))
        {
            return Err(BridgeError::Configuration);
        }
        Ok(())
    }
}

/// Encode all positions and rotations for one host time in one immediate OSC bundle.
/// An empty result means the loss policy suppressed every tracker.
pub fn encode_trackers(
    t: HostTime,
    poses: &[TrackerPose],
    config: &OutputConfig,
) -> Result<Vec<u8>, BridgeError> {
    config.validate()?;
    if poses.len() > 8 {
        return Err(BridgeError::InvalidPose);
    }
    let mut seen = BTreeSet::new();
    let mut content = Vec::with_capacity(poses.len() * 2);
    for tracker in poses {
        if tracker.time != t || !seen.insert(tracker.role) {
            return Err(BridgeError::InvalidPose);
        }
        let lost = tracker.quality == TrackingQuality::Lost
            || tracker.rotation_quality == TrackingQuality::Lost;
        if lost {
            if matches!(config.lost_policy, LostPolicy::StopBatch) {
                return Ok(Vec::new());
            }
            continue;
        }
        if !tracker.pose.position.iter().all(|v| v.is_finite())
            || !tracker.pose.rotation.coords.iter().all(|v| v.is_finite())
            || (tracker.pose.rotation.norm_squared() - 1.0).abs() > 1e-6
        {
            return Err(BridgeError::InvalidPose);
        }
        let (position, rotation) = coords::to_unity(tracker.pose);
        let id = config.id(tracker.role);
        for (suffix, vector) in [("position", position), ("rotation", rotation)] {
            let values = [vector.x as f32, vector.y as f32, vector.z as f32];
            if !values.iter().all(|v| v.is_finite()) {
                return Err(BridgeError::InvalidPose);
            }
            content.push(OscPacket::Message(OscMessage {
                addr: format!("/tracking/trackers/{id}/{suffix}"),
                args: values.into_iter().map(OscType::Float).collect(),
            }));
        }
    }
    if content.is_empty() {
        return Ok(Vec::new());
    }
    // HostTime is monotonic, not an NTP timetag. (0, 1) means immediate in OSC.
    rosc::encoder::encode(&OscPacket::Bundle(OscBundle {
        timetag: OscTime {
            seconds: 0,
            fractional: 1,
        },
        content,
    }))
    .map_err(|_| BridgeError::InvalidOsc)
}

/// A nonblocking UDP sink that follows an expiring OSCQuery destination.
pub struct OscTrackerSink {
    socket: UdpSocket,
    target: OscTarget,
    policy: AddressPolicy,
    config: OutputConfig,
    last_sent: Option<Instant>,
}

impl OscTrackerSink {
    /// Bind a PCVR socket to loopback; use the same address family as discovery.
    pub fn bind_pcvr(
        ipv6: bool,
        target: OscTarget,
        config: OutputConfig,
    ) -> Result<Self, BridgeError> {
        let ip = if ipv6 {
            IpAddr::V6(Ipv6Addr::LOCALHOST)
        } else {
            IpAddr::V4(Ipv4Addr::LOCALHOST)
        };
        Self::bind(
            SocketAddr::new(ip, 0),
            target,
            AddressPolicy::loopback(),
            config,
        )
    }

    /// Bind a specific LAN interface and approve a Quest endpoint explicitly.
    /// Port changes on that approved IP may be supplied through the shared target.
    pub fn bind_approved(
        bind: SocketAddr,
        approved: SocketAddr,
        target: OscTarget,
        config: OutputConfig,
    ) -> Result<Self, BridgeError> {
        if !local_ip(bind.ip())
            || bind.ip().is_loopback()
            || approved.ip().is_loopback()
            || bind.is_ipv4() != approved.is_ipv4()
            || approved.port() == 0
        {
            return Err(BridgeError::AddressRejected);
        }
        let policy = AddressPolicy::exact_peer(approved.ip())?;
        let sink = Self::bind(bind, target, policy, config)?;
        sink.target
            .update(approved, &sink.policy, Duration::from_secs(10))?;
        Ok(sink)
    }

    fn bind(
        bind: SocketAddr,
        target: OscTarget,
        policy: AddressPolicy,
        config: OutputConfig,
    ) -> Result<Self, BridgeError> {
        config.validate()?;
        let socket = UdpSocket::bind(bind)?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            target,
            policy,
            config,
            last_sent: None,
        })
    }

    /// Return the actual bound endpoint.
    pub fn local_addr(&self) -> Result<SocketAddr, BridgeError> {
        Ok(self.socket.local_addr()?)
    }
}

impl TrackerSink for OscTrackerSink {
    type Error = BridgeError;

    fn send(&mut self, t: HostTime, poses: &[TrackerPose]) -> Result<(), BridgeError> {
        let target = self.target.current()?.ok_or(BridgeError::NoTarget)?;
        if !self.policy.permits(target) || target.is_ipv4() != self.socket.local_addr()?.is_ipv4() {
            return Err(BridgeError::AddressRejected);
        }
        let now = Instant::now();
        let period = Duration::from_secs_f64(1.0 / f64::from(self.config.rate_hz));
        if self
            .last_sent
            .is_some_and(|last| now.duration_since(last) < period)
        {
            return Ok(());
        }
        let bytes = encode_trackers(t, poses, &self.config)?;
        if !bytes.is_empty() {
            self.socket.send_to(&bytes, target)?;
            self.last_sent = Some(now);
        }
        Ok(())
    }
}
