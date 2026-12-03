//! Fail-closed destination and device-mode policy, without network or logging side effects.

use mocap_core::DeviceId;
use std::collections::BTreeSet;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};

/// Address scope used by the destination policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AddressClass {
    Loopback,
    PrivateLan,
    LinkLocal,
    UniqueLocalV6,
    CarrierGradeNat,
    Multicast { is_mdns: bool },
    Unspecified,
    Documentation,
    Global,
}

fn canonical(ip: IpAddr) -> IpAddr {
    match ip {
        IpAddr::V6(v6) => v6.to_ipv4_mapped().map(IpAddr::V4).unwrap_or(ip),
        IpAddr::V4(_) => ip,
    }
}

/// Classify an IP, treating IPv4-mapped IPv6 as its embedded IPv4 address.
pub fn classify(ip: IpAddr) -> AddressClass {
    use AddressClass::*;
    match canonical(ip) {
        IpAddr::V4(ip) => {
            let [a, b, _, _] = ip.octets();
            if ip.is_unspecified() {
                Unspecified
            } else if ip.is_loopback() {
                Loopback
            } else if a == 10 || (a == 172 && (16..=31).contains(&b)) || (a == 192 && b == 168) {
                PrivateLan
            } else if ip.is_link_local() {
                LinkLocal
            } else if a == 100 && (64..=127).contains(&b) {
                CarrierGradeNat
            } else if ip.is_multicast() {
                Multicast {
                    is_mdns: ip == Ipv4Addr::new(224, 0, 0, 251),
                }
            } else if ip.is_documentation() {
                Documentation
            } else {
                Global
            }
        }
        IpAddr::V6(ip) => {
            let s = ip.segments();
            if ip.is_unspecified() {
                Unspecified
            } else if ip.is_loopback() {
                Loopback
            } else if s[0] & 0xffc0 == 0xfe80 {
                LinkLocal
            } else if s[0] & 0xfe00 == 0xfc00 {
                UniqueLocalV6
            } else if ip.is_multicast() {
                Multicast {
                    is_mdns: ip == Ipv6Addr::new(0xff02, 0, 0, 0, 0, 0, 0, 0xfb),
                }
            } else if (s[0] == 0x2001 && s[1] == 0xdb8) || (s[0] == 0x3fff && s[1] & 0xf000 == 0) {
                Documentation
            } else {
                Global
            }
        }
    }
}

fn is_lan(ip: IpAddr) -> bool {
    matches!(
        classify(ip),
        AddressClass::PrivateLan | AddressClass::LinkLocal | AddressClass::UniqueLocalV6
    )
}

/// Protected payload categories; numeric keypoints are also private data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataClass {
    RawVideo,
    EncodedVideo,
    Keypoints2D,
    CalibrationFeatures,
    TimeSync,
    Health,
    TrackerPose,
    HeadWristInput,
    DiagnosticsNumeric,
    PairingSecret,
}

/// A per-device processing choice. This value alone does not grant consent.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ProcessingMode {
    #[default]
    KeypointsOnly,
    LanVideo,
}

impl ProcessingMode {
    /// Check the payload category; destination authorization is a separate gate.
    pub fn allows(self, data: DataClass) -> bool {
        self == Self::LanVideo || !matches!(data, DataClass::RawVideo | DataClass::EncodedVideo)
    }
}

/// Device-originated consent, bound to the authenticated device and consumed on use.
///
/// Not deserializable and has no PC settings constructor. Rust cannot prove the origin
/// of input: the authenticated device handler must be the sole caller of the constructor.
#[derive(Debug)]
pub struct DeviceSideConsent {
    device: DeviceId,
    mode: ProcessingMode,
}

impl DeviceSideConsent {
    /// Construct only after an authenticated device reports its user's explicit choice.
    /// Never call from PC UI, remote configuration, defaults, or performance fallback.
    pub fn from_authenticated_device_input(device: DeviceId, mode: ProcessingMode) -> Self {
        Self { device, mode }
    }
}

/// Stores one device's mode, with no PC-side setter or automatic video fallback.
#[derive(Debug)]
pub struct DeviceProcessingMode {
    device: DeviceId,
    mode: ProcessingMode,
}

impl DeviceProcessingMode {
    /// New sessions start with video transmission disabled.
    pub fn new(device: DeviceId) -> Self {
        Self {
            device,
            mode: ProcessingMode::default(),
        }
    }

    /// Read the effective processing choice.
    pub fn mode(&self) -> ProcessingMode {
        self.mode
    }

    /// Apply a device-side choice; consent from another device is rejected.
    pub fn change(&mut self, consent: DeviceSideConsent) -> Result<(), Denied> {
        if consent.device != self.device {
            return Err(Denied::ConsentDeviceMismatch);
        }
        self.mode = consent.mode;
        Ok(())
    }

    /// Test the effective mode before enqueueing a payload.
    pub fn allows(&self, data: DataClass) -> bool {
        self.mode.allows(data)
    }
}

/// Identity and endpoint established by mutual authentication, never by discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuthorizedPeer {
    device: DeviceId,
    endpoint: SocketAddr,
}

impl AuthorizedPeer {
    /// Call only after verifying the paired key, approval, session and actual endpoint.
    pub fn from_authenticated_session(device: DeviceId, endpoint: SocketAddr) -> Self {
        Self { device, endpoint }
    }

    /// Paired identity attached to this endpoint.
    pub fn device(self) -> DeviceId {
        self.device
    }
}

/// Intended use of an endpoint; discovery grants no streaming authority.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Purpose {
    DeviceStream,
    OscPcvr,
    OscStandaloneQuest,
    VmcOutput,
    MdnsDiscovery,
    LocalHttpServerBind,
}

/// Actual endpoint and authenticated identity supplied by the transport boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Destination {
    pub addr: SocketAddr,
    pub peer: Option<AuthorizedPeer>,
    pub purpose: Purpose,
}

/// Fixed reasons suitable for normal diagnostics, without payloads or secrets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum Denied {
    #[error("address scope is not permitted for this purpose")]
    AddressScope,
    #[error("mutually authenticated peer is required")]
    UnauthenticatedPeer,
    #[error("destination differs from authenticated endpoint")]
    PeerEndpointMismatch,
    #[error("effective processing mode belongs to a different authenticated device")]
    PeerDeviceMismatch,
    #[error("standalone OSC address has not been explicitly approved")]
    QuestNotApproved,
    #[error("VMC destination has not been explicitly approved")]
    VmcNotApproved,
    #[error("listener interface has not been selected")]
    InterfaceNotSelected,
    #[error("only the link-local mDNS group and port are permitted")]
    NotMdns,
    #[error("relay or overlay paths are forbidden")]
    RelayedPath,
    #[error("device-side consent belongs to a different device")]
    ConsentDeviceMismatch,
    #[error("payload is forbidden by the effective device mode")]
    DataNotAllowed,
}

/// Explicit interface and OSC allowlists. Default permits loopback binds only.
#[derive(Debug, Clone, Default)]
pub struct Policy {
    interfaces: BTreeSet<IpAddr>,
    quest_addresses: BTreeSet<IpAddr>,
    vmc_addresses: BTreeSet<SocketAddr>,
}

impl Policy {
    /// Select exact local interfaces before creating listeners; wildcards are rejected.
    pub fn new(interfaces: impl IntoIterator<Item = IpAddr>) -> Result<Self, Denied> {
        let mut policy = Self::default();
        for ip in interfaces {
            if !is_lan(ip) && classify(ip) != AddressClass::Loopback {
                return Err(Denied::AddressScope);
            }
            policy.interfaces.insert(canonical(ip));
        }
        Ok(policy)
    }

    /// Record the user's explicit standalone-Quest LAN address approval.
    pub fn approve_standalone_quest(&mut self, ip: IpAddr) -> Result<(), Denied> {
        if !is_lan(ip) {
            return Err(Denied::AddressScope);
        }
        self.quest_addresses.insert(canonical(ip));
        Ok(())
    }

    /// Remove OSC approval immediately, including approval through a mapped address.
    pub fn revoke_standalone_quest(&mut self, ip: IpAddr) {
        self.quest_addresses.remove(&canonical(ip));
    }

    /// Approve one exact private VMC endpoint after explicit local UI input.
    pub fn approve_vmc_output(&mut self, addr: SocketAddr) -> Result<(), Denied> {
        if addr.port() == 0
            || !matches!(
                classify(addr.ip()),
                AddressClass::PrivateLan | AddressClass::UniqueLocalV6
            )
        {
            return Err(Denied::AddressScope);
        }
        self.vmc_addresses
            .insert(SocketAddr::new(canonical(addr.ip()), addr.port()));
        Ok(())
    }

    /// Revoke the exact VMC endpoint independently of Quest approval.
    pub fn revoke_vmc_output(&mut self, addr: SocketAddr) {
        self.vmc_addresses
            .remove(&SocketAddr::new(canonical(addr.ip()), addr.port()));
    }

    /// Authorize the actual endpoint before bind, connect or send. Never selects fallback.
    pub fn authorize(&self, destination: &Destination) -> Result<(), Denied> {
        let ip = destination.addr.ip();
        match destination.purpose {
            Purpose::DeviceStream => {
                if !is_lan(ip) {
                    return Err(Denied::AddressScope);
                }
                let peer = destination.peer.ok_or(Denied::UnauthenticatedPeer)?;
                // Full equality preserves IPv6 link-local scope IDs and the session port.
                if peer.endpoint != destination.addr {
                    return Err(Denied::PeerEndpointMismatch);
                }
            }
            Purpose::OscPcvr => {
                if classify(ip) != AddressClass::Loopback {
                    return Err(Denied::AddressScope);
                }
            }
            Purpose::OscStandaloneQuest => {
                if !is_lan(ip) {
                    return Err(Denied::AddressScope);
                }
                if !self.quest_addresses.contains(&canonical(ip)) {
                    return Err(Denied::QuestNotApproved);
                }
            }
            Purpose::VmcOutput => {
                if destination.addr.port() == 0 {
                    return Err(Denied::AddressScope);
                }
                if classify(ip) != AddressClass::Loopback {
                    if !matches!(
                        classify(ip),
                        AddressClass::PrivateLan | AddressClass::UniqueLocalV6
                    ) {
                        return Err(Denied::AddressScope);
                    }
                    if !self
                        .vmc_addresses
                        .contains(&SocketAddr::new(canonical(ip), destination.addr.port()))
                    {
                        return Err(Denied::VmcNotApproved);
                    }
                }
            }
            Purpose::MdnsDiscovery => {
                if classify(ip) != (AddressClass::Multicast { is_mdns: true })
                    || destination.addr.port() != 5353
                {
                    return Err(Denied::NotMdns);
                }
            }
            Purpose::LocalHttpServerBind => {
                if classify(ip) != AddressClass::Loopback {
                    if !is_lan(ip) {
                        return Err(Denied::AddressScope);
                    }
                    if !self.interfaces.contains(&canonical(ip)) {
                        return Err(Denied::InterfaceNotSelected);
                    }
                }
            }
        }
        Ok(())
    }

    /// Combine device mode and endpoint checks at the outgoing payload boundary.
    pub fn authorize_data(
        &self,
        destination: &Destination,
        mode: &DeviceProcessingMode,
        data: DataClass,
    ) -> Result<(), Denied> {
        if !mode.allows(data) {
            return Err(Denied::DataNotAllowed);
        }
        self.authorize(destination)?;
        if destination.purpose == Purpose::DeviceStream
            && destination
                .peer
                .is_none_or(|peer| peer.device != mode.device)
        {
            return Err(Denied::PeerDeviceMismatch);
        }
        Ok(())
    }

    /// Recheck the observed path after ICE restart, reconnect, or interface changes.
    /// Callers must stop traffic on failure and reauthenticate changed endpoints.
    pub fn revalidate(&self, destination: &Destination, relayed: bool) -> Result<(), Denied> {
        if relayed {
            return Err(Denied::RelayedPath);
        }
        self.authorize(destination)
    }
}

/// Log redaction helpers. Normal logs must not contain joint coordinates, images,
/// invite secrets, full SDP or private keys. Numeric diagnostics must be aggregates.
pub mod redact {
    use std::fmt;

    /// Formatting-safe wrapper; deliberately does not implement serialization.
    pub struct Secret<T>(T);

    impl<T> Secret<T> {
        /// Wrap a secret before passing it across logging boundaries.
        pub fn new(value: T) -> Self {
            Self(value)
        }

        /// Access explicitly for protocol or cryptographic use, never for normal logs.
        pub fn expose(&self) -> &T {
            &self.0
        }
    }

    impl<T> fmt::Debug for Secret<T> {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("[redacted]")
        }
    }

    impl<T> fmt::Display for Secret<T> {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("[redacted]")
        }
    }

    /// Return fixed-schema aggregate counts only; never copy SDP lines or addresses.
    pub fn redact_sdp(sdp: &str) -> String {
        let mut media_sections = 0usize;
        let mut candidates = 0usize;
        for line in sdp.lines() {
            if line.starts_with("m=") {
                media_sections += 1;
            }
            if line.starts_with("a=candidate:") {
                candidates += 1;
            }
        }
        format!("SDP [redacted]: media_sections={media_sections}, candidates={candidates}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ip(text: &str) -> IpAddr {
        text.parse().expect("synthetic IP")
    }

    #[test]
    fn address_boundaries() {
        use AddressClass::*;
        let cases = [
            ("0.0.0.0", Unspecified),
            ("0.0.0.1", Global),
            ("9.255.255.255", Global),
            ("10.0.0.0", PrivateLan),
            ("10.255.255.255", PrivateLan),
            ("11.0.0.0", Global),
            ("126.255.255.255", Global),
            ("127.0.0.0", Loopback),
            ("127.255.255.255", Loopback),
            ("128.0.0.0", Global),
            ("172.15.255.255", Global),
            ("172.16.0.0", PrivateLan),
            ("172.31.255.255", PrivateLan),
            ("172.32.0.0", Global),
            ("192.167.255.255", Global),
            ("192.168.0.0", PrivateLan),
            ("192.168.255.255", PrivateLan),
            ("192.169.0.0", Global),
            ("169.253.255.255", Global),
            ("169.254.0.0", LinkLocal),
            ("169.254.255.255", LinkLocal),
            ("169.255.0.0", Global),
            ("100.63.255.255", Global),
            ("100.64.0.0", CarrierGradeNat),
            ("100.127.255.255", CarrierGradeNat),
            ("100.128.0.0", Global),
            ("223.255.255.255", Global),
            ("224.0.0.0", Multicast { is_mdns: false }),
            ("224.0.0.251", Multicast { is_mdns: true }),
            ("239.255.255.255", Multicast { is_mdns: false }),
            ("240.0.0.0", Global),
            ("::", Unspecified),
            ("::1", Loopback),
            ("::2", Global),
            ("fe7f:ffff:ffff:ffff:ffff:ffff:ffff:ffff", Global),
            ("fe80::", LinkLocal),
            ("febf:ffff:ffff:ffff:ffff:ffff:ffff:ffff", LinkLocal),
            ("fec0::", Global),
            ("fbff:ffff:ffff:ffff:ffff:ffff:ffff:ffff", Global),
            ("fc00::", UniqueLocalV6),
            ("fdff:ffff:ffff:ffff:ffff:ffff:ffff:ffff", UniqueLocalV6),
            ("fe00::", Global),
            ("feff:ffff:ffff:ffff:ffff:ffff:ffff:ffff", Global),
            ("ff00::", Multicast { is_mdns: false }),
            ("ff02::fb", Multicast { is_mdns: true }),
            (
                "ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff",
                Multicast { is_mdns: false },
            ),
            ("2001:db7:ffff:ffff:ffff:ffff:ffff:ffff", Global),
            ("2001:db8::", Documentation),
            ("2001:db8:ffff:ffff:ffff:ffff:ffff:ffff", Documentation),
            ("2001:db9::", Global),
            ("3ffe:ffff:ffff:ffff:ffff:ffff:ffff:ffff", Global),
            ("3fff::", Documentation),
            ("3fff:fff:ffff:ffff:ffff:ffff:ffff:ffff", Documentation),
            ("3fff:1000::", Global),
            ("2000::", Global),
        ];
        for (address, expected) in cases {
            assert_eq!(classify(ip(address)), expected, "{address}");
        }
        for (start, end, before, after) in [
            ("192.0.2.0", "192.0.2.255", "192.0.1.255", "192.0.3.0"),
            (
                "198.51.100.0",
                "198.51.100.255",
                "198.51.99.255",
                "198.51.101.0",
            ),
            (
                "203.0.113.0",
                "203.0.113.255",
                "203.0.112.255",
                "203.0.114.0",
            ),
        ] {
            assert_eq!(classify(ip(start)), Documentation);
            assert_eq!(classify(ip(end)), Documentation);
            assert_eq!(classify(ip(before)), Global);
            assert_eq!(classify(ip(after)), Global);
        }
    }

    #[test]
    fn mapped_ipv4_preserves_every_class() {
        for address in [
            "0.0.0.0",
            "127.0.0.1",
            "10.0.0.1",
            "169.254.0.1",
            "100.64.0.1",
            "224.0.0.251",
            "224.0.0.252",
            "192.0.2.1",
            "8.0.0.1",
        ] {
            let v4: Ipv4Addr = address.parse().expect("synthetic v4");
            assert_eq!(
                classify(IpAddr::V6(v4.to_ipv6_mapped())),
                classify(IpAddr::V4(v4))
            );
        }
        // IPv4-compatible IPv6 is not the mapped-address format.
        assert_eq!(classify(ip("::10.0.0.1")), AddressClass::Global);
    }

    fn destination(address: &str, purpose: Purpose, authenticated: bool) -> Destination {
        let addr = SocketAddr::new(
            ip(address),
            if purpose == Purpose::MdnsDiscovery {
                5353
            } else {
                9000
            },
        );
        Destination {
            addr,
            purpose,
            peer: authenticated
                .then(|| AuthorizedPeer::from_authenticated_session(DeviceId(1), addr)),
        }
    }

    #[test]
    fn every_purpose_rejects_other_scopes() {
        let addresses = [
            "127.0.0.1",
            "10.0.0.1",
            "172.16.0.1",
            "192.168.0.1",
            "169.254.0.1",
            "fe80::1",
            "fd00::1",
            "100.64.0.1",
            "224.0.0.251",
            "ff02::fb",
            "224.0.0.252",
            "ff05::fb",
            "0.0.0.0",
            "::",
            "192.0.2.1",
            "2001:db8::1",
            "3fff::1",
            "8.0.0.1",
            "2000::1",
            "::ffff:10.0.0.1",
            "::ffff:192.0.2.1",
            "::ffff:127.0.0.1",
        ];
        let mut policy = Policy::new(addresses.iter().map(|a| ip(a)).filter(|a| is_lan(*a)))
            .expect("LAN selection");
        for a in &addresses {
            if is_lan(ip(a)) {
                policy
                    .approve_standalone_quest(ip(a))
                    .expect("LAN approval");
            }
        }
        for purpose in [
            Purpose::DeviceStream,
            Purpose::OscPcvr,
            Purpose::OscStandaloneQuest,
            Purpose::VmcOutput,
            Purpose::MdnsDiscovery,
            Purpose::LocalHttpServerBind,
        ] {
            for address in addresses {
                let class = classify(ip(address));
                let allowed = match purpose {
                    Purpose::DeviceStream | Purpose::OscStandaloneQuest => is_lan(ip(address)),
                    Purpose::OscPcvr => class == AddressClass::Loopback,
                    Purpose::VmcOutput => class == AddressClass::Loopback,
                    Purpose::MdnsDiscovery => class == (AddressClass::Multicast { is_mdns: true }),
                    Purpose::LocalHttpServerBind => {
                        is_lan(ip(address)) || class == AddressClass::Loopback
                    }
                };
                assert_eq!(
                    policy
                        .authorize(&destination(address, purpose, true))
                        .is_ok(),
                    allowed,
                    "{purpose:?} {address}"
                );
            }
        }
    }

    #[test]
    fn authentication_approvals_interfaces_and_path_changes() {
        let policy = Policy::default();
        let mut stream = destination("10.0.0.1", Purpose::DeviceStream, false);
        assert_eq!(policy.authorize(&stream), Err(Denied::UnauthenticatedPeer));
        stream.peer = destination("10.0.0.2", Purpose::DeviceStream, true).peer;
        assert_eq!(policy.authorize(&stream), Err(Denied::PeerEndpointMismatch));
        stream = destination("10.0.0.1", Purpose::DeviceStream, true);
        assert_eq!(policy.revalidate(&stream, false), Ok(()));
        assert_eq!(policy.revalidate(&stream, true), Err(Denied::RelayedPath));
        stream.addr = SocketAddr::new(ip("192.0.2.1"), 9000);
        assert_eq!(policy.revalidate(&stream, false), Err(Denied::AddressScope));
        let mut scoped = destination("fe80::1", Purpose::DeviceStream, false);
        scoped.addr = "[fe80::1%2]:9000".parse().expect("scope");
        scoped.peer = Some(AuthorizedPeer::from_authenticated_session(
            DeviceId(1),
            scoped.addr,
        ));
        assert_eq!(policy.authorize(&scoped), Ok(()));
        scoped.addr = "[fe80::1%3]:9000".parse().expect("different scope");
        assert_eq!(
            policy.revalidate(&scoped, false),
            Err(Denied::PeerEndpointMismatch)
        );
        let quest = destination("10.0.0.1", Purpose::OscStandaloneQuest, false);
        assert_eq!(policy.authorize(&quest), Err(Denied::QuestNotApproved));
        let mut policy = policy;
        policy
            .approve_standalone_quest(ip("::ffff:10.0.0.1"))
            .expect("approval");
        assert_eq!(policy.authorize(&quest), Ok(()));
        policy.revoke_standalone_quest(ip("10.0.0.1"));
        assert_eq!(policy.authorize(&quest), Err(Denied::QuestNotApproved));
        assert_eq!(
            policy.approve_standalone_quest(ip("192.0.2.1")),
            Err(Denied::AddressScope)
        );
        let bind = destination("10.0.0.1", Purpose::LocalHttpServerBind, false);
        assert_eq!(policy.authorize(&bind), Err(Denied::InterfaceNotSelected));
        assert_eq!(
            Policy::new([ip("10.0.0.1")])
                .expect("selected")
                .authorize(&bind),
            Ok(())
        );
        for a in ["0.0.0.0", "::", "2000::1", "100.64.0.1", "192.0.2.1"] {
            assert_eq!(Policy::new([ip(a)]).err(), Some(Denied::AddressScope));
        }
        let mut mdns = destination("ff02::fb", Purpose::MdnsDiscovery, false);
        mdns.addr.set_port(9000);
        assert_eq!(policy.authorize(&mdns), Err(Denied::NotMdns));
    }

    #[test]
    fn vmc_requires_separate_exact_endpoint_approval() {
        let mut policy = Policy::default();
        let mut d = Destination {
            addr: "10.0.0.1:39539".parse().unwrap(),
            peer: None,
            purpose: Purpose::VmcOutput,
        };
        policy.approve_standalone_quest(d.addr.ip()).unwrap();
        assert_eq!(policy.authorize(&d), Err(Denied::VmcNotApproved));
        policy.approve_vmc_output(d.addr).unwrap();
        assert_eq!(policy.authorize(&d), Ok(()));
        d.addr.set_port(39540);
        assert_eq!(policy.authorize(&d), Err(Denied::VmcNotApproved));
        d.addr = "[::ffff:10.0.0.1]:39539".parse().unwrap();
        assert_eq!(policy.authorize(&d), Ok(()));
        policy.revoke_vmc_output(d.addr);
        assert_eq!(policy.authorize(&d), Err(Denied::VmcNotApproved));
        for address in [
            "192.0.2.1:39539",
            "[2001:db8::1]:39539",
            "169.254.0.1:39539",
            "100.64.0.1:39539",
            "224.0.0.251:39539",
            "0.0.0.0:39539",
            "127.0.0.1:0",
        ] {
            d.addr = address.parse().unwrap();
            assert_eq!(policy.authorize(&d), Err(Denied::AddressScope));
            assert!(policy.approve_vmc_output(d.addr).is_err());
        }
        d.addr = "[::1]:39539".parse().unwrap();
        assert_eq!(policy.authorize(&d), Ok(()));
        d.addr = "[fd00::1]:39539".parse().unwrap();
        assert_eq!(policy.authorize(&d), Err(Denied::VmcNotApproved));
        policy.approve_vmc_output(d.addr).unwrap();
        assert_eq!(policy.authorize(&d), Ok(()));
    }

    #[test]
    fn device_mode_requires_matching_device_consent() {
        let all = [
            DataClass::RawVideo,
            DataClass::EncodedVideo,
            DataClass::Keypoints2D,
            DataClass::CalibrationFeatures,
            DataClass::TimeSync,
            DataClass::Health,
            DataClass::TrackerPose,
            DataClass::HeadWristInput,
            DataClass::DiagnosticsNumeric,
            DataClass::PairingSecret,
        ];
        let mut mode = DeviceProcessingMode::new(DeviceId(1));
        assert_eq!(mode.mode(), ProcessingMode::KeypointsOnly);
        for data in all {
            assert_eq!(
                mode.allows(data),
                !matches!(data, DataClass::RawVideo | DataClass::EncodedVideo)
            );
            assert!(ProcessingMode::LanVideo.allows(data));
        }
        assert_eq!(
            mode.change(DeviceSideConsent::from_authenticated_device_input(
                DeviceId(2),
                ProcessingMode::LanVideo
            )),
            Err(Denied::ConsentDeviceMismatch)
        );
        assert_eq!(mode.mode(), ProcessingMode::KeypointsOnly);
        let stream = destination("10.0.0.1", Purpose::DeviceStream, true);
        let policy = Policy::default();
        assert_eq!(
            policy.authorize_data(&stream, &mode, DataClass::EncodedVideo),
            Err(Denied::DataNotAllowed)
        );
        mode.change(DeviceSideConsent::from_authenticated_device_input(
            DeviceId(1),
            ProcessingMode::LanVideo,
        ))
        .expect("device consent");
        assert_eq!(
            policy.authorize_data(&stream, &mode, DataClass::EncodedVideo),
            Ok(())
        );
        let other_peer = Destination {
            peer: Some(AuthorizedPeer::from_authenticated_session(
                DeviceId(2),
                stream.addr,
            )),
            ..stream
        };
        assert_eq!(
            policy.authorize_data(&other_peer, &mode, DataClass::EncodedVideo),
            Err(Denied::PeerDeviceMismatch)
        );
        mode.change(DeviceSideConsent::from_authenticated_device_input(
            DeviceId(1),
            ProcessingMode::KeypointsOnly,
        ))
        .expect("device choice");
        assert!(!mode.allows(DataClass::EncodedVideo));
    }

    #[test]
    fn secrets_and_arbitrary_sdp_are_not_logged() {
        let secret = redact::Secret::new("synthetic-secret");
        assert_eq!(format!("{secret} {secret:?}"), "[redacted] [redacted]");
        assert_eq!(*secret.expose(), "synthetic-secret");
        let summary = redact::redact_sdp(
            "v=0\r\nc=IN IP4 192.0.2.1\r\nm=video 9000 UDP 96\r\na=candidate:1 1 UDP 1 198.51.100.1 9000 typ host\r\na=ice-pwd:synthetic-secret\r\na=unknown:2001:db8::1\r\n",
        );
        assert_eq!(summary, "SDP [redacted]: media_sections=1, candidates=1");
        assert_eq!(
            redact::redact_sdp("untrusted arbitrary text"),
            "SDP [redacted]: media_sections=0, candidates=0"
        );
    }
}
