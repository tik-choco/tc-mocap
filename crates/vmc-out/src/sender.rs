use crate::{HumanoidFrame, VmcError, encode_frame_bundles};
use mocap_privacy_policy::{AddressClass, Destination, Policy, Purpose, classify};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

/// A fixed endpoint authorized for VMC by the caller's privacy policy.
/// This is not serializable; construct again when approvals change.
pub struct AuthorizedDestination {
    destination: Destination,
}

impl AuthorizedDestination {
    /// Accept only the VMC purpose and recheck approval before creating the token.
    pub fn new(policy: &Policy, destination: Destination) -> Result<Self, VmcError> {
        if !matches!(destination.purpose, Purpose::VmcOutput) || destination.addr.port() == 0 {
            return Err(VmcError::AddressRejected);
        }
        policy.authorize(&destination)?;
        Ok(Self { destination })
    }
}

/// A non-sleeping maximum-rate gate, capped at 60 Hz.
pub struct RateLimiter {
    period: Duration,
    last: Option<Instant>,
}

impl RateLimiter {
    pub fn new(rate_hz: u16) -> Result<Self, VmcError> {
        if !(1..=60).contains(&rate_hz) {
            return Err(VmcError::Configuration);
        }
        Ok(Self {
            period: Duration::from_secs_f64(1. / f64::from(rate_hz)),
            last: None,
        })
    }

    /// Test without consuming the slot. Backwards time is not ready.
    pub fn ready(&self, now: Instant) -> bool {
        self.last.is_none_or(|last| {
            now.checked_duration_since(last)
                .is_some_and(|d| d >= self.period)
        })
    }

    /// Consume a ready slot; returns false for rate-limited calls.
    pub fn allow(&mut self, now: Instant) -> bool {
        if !self.ready(now) {
            return false;
        }
        self.last = Some(now);
        true
    }
}

/// Non-blocking UDP output; a full OS queue drops the current frame.
pub struct VmcSink {
    socket: UdpSocket,
    target: SocketAddr,
    limiter: RateLimiter,
}

impl VmcSink {
    /// Default local VMC protocol receiver, 127.0.0.1:39539, maximum 60 Hz.
    pub fn new() -> Result<Self, VmcError> {
        Self::loopback(SocketAddr::from((Ipv4Addr::LOCALHOST, 39539)), 60)
    }

    /// Select a loopback receiver and a rate in 1..=60 Hz.
    pub fn loopback(target: SocketAddr, rate_hz: u16) -> Result<Self, VmcError> {
        if !target.ip().is_loopback() || target.port() == 0 {
            return Err(VmcError::AddressRejected);
        }
        let ip = if target.is_ipv4() {
            IpAddr::V4(Ipv4Addr::LOCALHOST)
        } else {
            IpAddr::V6(Ipv6Addr::LOCALHOST)
        };
        Self::bind(SocketAddr::new(ip, 0), target, rate_hz)
    }

    /// Bind one explicit local interface and send to a previously authorized endpoint.
    /// The caller must drop this sink immediately when approval is revoked.
    pub fn approved(
        bind: SocketAddr,
        target: AuthorizedDestination,
        rate_hz: u16,
    ) -> Result<Self, VmcError> {
        let target = target.destination.addr;
        if bind.is_ipv4() != target.is_ipv4()
            || !matches!(
                classify(bind.ip()),
                AddressClass::Loopback
                    | AddressClass::PrivateLan
                    | AddressClass::LinkLocal
                    | AddressClass::UniqueLocalV6
            )
            || (classify(bind.ip()) == AddressClass::Loopback)
                != (classify(target.ip()) == AddressClass::Loopback)
        {
            return Err(VmcError::AddressRejected);
        }
        Self::bind(bind, target, rate_hz)
    }

    fn bind(bind: SocketAddr, target: SocketAddr, rate_hz: u16) -> Result<Self, VmcError> {
        let limiter = RateLimiter::new(rate_hz)?;
        let socket = UdpSocket::bind(bind)?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            target,
            limiter,
        })
    }

    pub fn local_addr(&self) -> Result<SocketAddr, VmcError> {
        Ok(self.socket.local_addr()?)
    }

    /// Send all frame bundles; returns the datagram count (zero when rate-limited).
    /// Validation completes before any send. UDP loss/partial delivery is possible.
    pub fn send(&mut self, frame: &HumanoidFrame, time: f32) -> Result<usize, VmcError> {
        let now = Instant::now();
        if !self.limiter.ready(now) {
            return Ok(0);
        }
        let packets = encode_frame_bundles(frame, time)?;
        // Reserve before I/O so repeated partial failures cannot exceed the rate cap.
        self.limiter.allow(now);
        for packet in &packets {
            if self.socket.send_to(packet, self.target)? != packet.len() {
                return Err(VmcError::Io(std::io::Error::new(
                    std::io::ErrorKind::WriteZero,
                    "partial UDP datagram",
                )));
            }
        }
        Ok(packets.len())
    }
}
