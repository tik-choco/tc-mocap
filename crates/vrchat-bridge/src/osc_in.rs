//! Validated head/wrist input. Bundle timetags are never treated as host time.

use crate::{AddressPolicy, BridgeError, coords, network::local_ip};
use mocap_core::{HostClock, HostTime, Vec3, VrDevice, VrPoseSample, VrPoseSource};
use rosc::{OscMessage, OscPacket, OscType};
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::{Arc, Mutex};
use tokio::net::UdpSocket;

const MAX_PACKET: usize = 8192;

fn index(device: VrDevice) -> usize {
    match device {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}

// Bound recursion before invoking rosc's recursive decoder on untrusted bundles.
fn validate_framing(bytes: &[u8]) -> Result<(), BridgeError> {
    if bytes.is_empty() || bytes.len() > MAX_PACKET {
        return Err(BridgeError::InvalidOsc);
    }
    let mut stack = vec![(bytes, 0)];
    let mut elements = 0;
    while let Some((packet, depth)) = stack.pop() {
        elements += 1;
        if depth > 8 || elements > 128 {
            return Err(BridgeError::InvalidOsc);
        }
        if packet.starts_with(b"#bundle\0") {
            let mut remainder = packet.get(16..).ok_or(BridgeError::InvalidOsc)?;
            while !remainder.is_empty() {
                let header: [u8; 4] = remainder
                    .get(..4)
                    .ok_or(BridgeError::InvalidOsc)?
                    .try_into()
                    .map_err(|_| BridgeError::InvalidOsc)?;
                let len = i32::from_be_bytes(header);
                if len <= 0 {
                    return Err(BridgeError::InvalidOsc);
                }
                let end = 4 + len as usize;
                let child = remainder.get(4..end).ok_or(BridgeError::InvalidOsc)?;
                stack.push((child, depth + 1));
                if stack.len() > 128 {
                    return Err(BridgeError::InvalidOsc);
                }
                remainder = &remainder[end..];
            }
        } else {
            // Unknown messages must not exhaust the OSC array decoder's stack.
            if !packet.starts_with(b"/") {
                return Err(BridgeError::InvalidOsc);
            }
            let address_end = packet
                .iter()
                .position(|v| *v == 0)
                .ok_or(BridgeError::InvalidOsc)?;
            let tag_start = (address_end + 4) & !3;
            let tags = packet.get(tag_start..).ok_or(BridgeError::InvalidOsc)?;
            let tag_end = tags
                .iter()
                .position(|v| *v == 0)
                .ok_or(BridgeError::InvalidOsc)?;
            if tags.first() != Some(&b',') || tag_end > 128 {
                return Err(BridgeError::InvalidOsc);
            }
            let mut arrays = 0_u8;
            for tag in &tags[1..tag_end] {
                if *tag == b'[' {
                    arrays += 1;
                }
                if *tag == b']' {
                    arrays = arrays.checked_sub(1).ok_or(BridgeError::InvalidOsc)?;
                }
                if arrays > 8 {
                    return Err(BridgeError::InvalidOsc);
                }
            }
            if arrays != 0 {
                return Err(BridgeError::InvalidOsc);
            }
        }
    }
    Ok(())
}

fn message_sample(
    message: OscMessage,
    received_at: HostTime,
) -> Result<Option<VrPoseSample>, BridgeError> {
    let device = match message.addr.as_str() {
        "/tracking/vrsystem/head/pose" => VrDevice::Head,
        "/tracking/vrsystem/leftwrist/pose" => VrDevice::LeftWrist,
        "/tracking/vrsystem/rightwrist/pose" => VrDevice::RightWrist,
        _ => return Ok(None),
    };
    let mut values = [0.0_f64; 6];
    if message.args.len() != values.len() {
        return Err(BridgeError::InvalidPose);
    }
    for (slot, arg) in values.iter_mut().zip(message.args) {
        match arg {
            OscType::Float(value) if value.is_finite() => *slot = f64::from(value),
            _ => return Err(BridgeError::InvalidPose),
        }
    }
    Ok(Some(VrPoseSample {
        device,
        received_at,
        pose: coords::from_unity(
            Vec3::new(values[0], values[1], values[2]),
            Vec3::new(values[3], values[4], values[5]),
        ),
    }))
}

/// Decode a complete datagram, validating recognized poses before publishing any.
pub fn decode_poses(bytes: &[u8], received_at: HostTime) -> Result<Vec<VrPoseSample>, BridgeError> {
    validate_framing(bytes)?;
    let (remainder, packet) =
        rosc::decoder::decode_udp(bytes).map_err(|_| BridgeError::InvalidOsc)?;
    if !remainder.is_empty() {
        return Err(BridgeError::InvalidOsc);
    }
    let mut samples = Vec::with_capacity(3);
    let mut stack = vec![packet];
    while let Some(packet) = stack.pop() {
        match packet {
            OscPacket::Message(message) => {
                if let Some(sample) = message_sample(message, received_at)? {
                    samples.push(sample);
                }
            }
            OscPacket::Bundle(bundle) => stack.extend(bundle.content.into_iter().rev()),
        }
    }
    Ok(samples)
}

/// Cloneable latest-pose source; drive reception by awaiting `receive_once` in a task.
#[derive(Clone)]
pub struct OscPoseReceiver {
    socket: Arc<UdpSocket>,
    policy: AddressPolicy,
    latest: Arc<Mutex<[Option<VrPoseSample>; 3]>>,
}

impl OscPoseReceiver {
    /// Bind only loopback (port zero lets the OS choose a free port).
    pub async fn bind_loopback(port: u16) -> Result<Self, BridgeError> {
        Self::bind(
            SocketAddr::from((Ipv4Addr::LOCALHOST, port)),
            AddressPolicy::loopback(),
        )
        .await
    }

    /// Bind a caller-approved interface and accept only the approved peer IP.
    pub async fn bind_approved(
        bind: SocketAddr,
        approved: SocketAddr,
    ) -> Result<Self, BridgeError> {
        if !local_ip(bind.ip()) || approved.port() == 0 {
            return Err(BridgeError::AddressRejected);
        }
        Self::bind(bind, AddressPolicy::exact_peer(approved.ip())?).await
    }

    async fn bind(bind: SocketAddr, policy: AddressPolicy) -> Result<Self, BridgeError> {
        Ok(Self {
            socket: Arc::new(UdpSocket::bind(bind).await?),
            policy,
            latest: Arc::new(Mutex::new([None; 3])),
        })
    }

    /// Return the actual UDP receive endpoint for OSCQuery advertisement.
    pub fn local_addr(&self) -> Result<SocketAddr, BridgeError> {
        Ok(self.socket.local_addr()?)
    }

    /// Receive one datagram; errors are surfaced with no coordinate payloads.
    pub async fn receive_once(&self) -> Result<usize, BridgeError> {
        let mut bytes = [0_u8; MAX_PACKET + 1];
        let (len, sender) = self.socket.recv_from(&mut bytes).await?;
        let received_at = HostClock::now();
        if !self.policy.permits(sender) {
            return Err(BridgeError::AddressRejected);
        }
        let samples = decode_poses(&bytes[..len], received_at)?;
        let count = samples.len();
        let mut latest = self.latest.lock().map_err(|_| BridgeError::State)?;
        for sample in samples {
            let slot = &mut latest[index(sample.device)];
            if slot.is_none_or(|old| old.received_at <= received_at) {
                *slot = Some(sample);
            }
        }
        Ok(count)
    }

    /// Clear poses after recentering or a VRChat session change.
    pub fn clear(&self) -> Result<(), BridgeError> {
        *self.latest.lock().map_err(|_| BridgeError::State)? = [None; 3];
        Ok(())
    }
}

impl VrPoseSource for OscPoseReceiver {
    fn latest(&self, device: VrDevice) -> Option<VrPoseSample> {
        self.latest
            .lock()
            .ok()
            .and_then(|latest| latest[index(device)])
    }
}
