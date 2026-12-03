use crate::BridgeError;
use std::net::{IpAddr, SocketAddr};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

/// Exact approved IPs for discovery; loopback is always permitted.
#[derive(Clone, Default)]
pub struct AddressPolicy {
    approved: Vec<IpAddr>,
    only_approved: bool,
}

impl AddressPolicy {
    /// Restrict all traffic to loopback.
    pub fn loopback() -> Self {
        Self::default()
    }

    /// Permit explicit LAN peers in addition to loopback (approval belongs to the caller).
    pub fn approved_lan(approved: Vec<IpAddr>) -> Result<Self, BridgeError> {
        if approved.iter().any(|ip| !local_ip(*ip)) {
            return Err(BridgeError::AddressRejected);
        }
        Ok(Self {
            approved,
            only_approved: false,
        })
    }

    pub(crate) fn exact_peer(ip: IpAddr) -> Result<Self, BridgeError> {
        let mut policy = Self::approved_lan(vec![ip])?;
        policy.only_approved = true;
        Ok(policy)
    }

    /// Check a numeric endpoint without DNS resolution.
    pub fn permits(&self, address: SocketAddr) -> bool {
        address.port() != 0
            && ((!self.only_approved && address.ip().is_loopback())
                || self.approved.contains(&address.ip()))
    }
}

pub(crate) fn local_ip(ip: IpAddr) -> bool {
    match ip {
        IpAddr::V4(v) => v.is_loopback() || v.is_private() || v.is_link_local(),
        IpAddr::V6(v) => v.is_loopback() || v.is_unique_local() || v.is_unicast_link_local(),
    }
}

/// Shared expiring destination; discovery and a tracker sink use the same handle.
#[derive(Clone, Default)]
pub struct OscTarget(Arc<RwLock<Option<TargetLease>>>);

struct TargetLease {
    address: SocketAddr,
    expires: Instant,
}

impl OscTarget {
    /// Start with no destination. Manual fallback is never enabled automatically.
    pub fn new() -> Self {
        Self::default()
    }

    /// Set an approved destination with a finite validity period.
    pub fn update(
        &self,
        address: SocketAddr,
        policy: &AddressPolicy,
        valid_for: Duration,
    ) -> Result<(), BridgeError> {
        if !policy.permits(address) {
            return Err(BridgeError::AddressRejected);
        }
        let expires = Instant::now()
            .checked_add(valid_for)
            .ok_or(BridgeError::Configuration)?;
        *self.0.write().map_err(|_| BridgeError::State)? = Some(TargetLease { address, expires });
        Ok(())
    }

    /// Get the current destination, dropping expired leases from consideration.
    pub fn current(&self) -> Result<Option<SocketAddr>, BridgeError> {
        let guard = self.0.read().map_err(|_| BridgeError::State)?;
        Ok(guard
            .as_ref()
            .filter(|lease| Instant::now() < lease.expires)
            .map(|lease| lease.address))
    }

    /// Stop output immediately when the service disappears or refresh fails.
    pub fn clear(&self) -> Result<(), BridgeError> {
        *self.0.write().map_err(|_| BridgeError::State)? = None;
        Ok(())
    }
}
