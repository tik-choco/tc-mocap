//! Loopback delivery to the SteamVR driver and its administration status.
mod install;

use crate::{
    Config,
    config::VrSource,
    engine::{Control, Input},
};
use mocap_core::{
    HostClock, HostTime, Pose3, Quat, TrackerPose, TrackerRole, TrackingQuality, VrDevice,
    VrPoseSample,
};
use mocap_steamvr_link::{
    DeviceFrame, DeviceSlot, Entry, MAX_DATAGRAM, Message, Pose, Quality, SequenceGuard,
    TrackerFrame, TrackerSlot, decode, encode,
};
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    hash::{BuildHasher, RandomState},
    net::{Ipv4Addr, SocketAddrV4, UdpSocket},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

#[cfg(test)]
pub(crate) use install::test_support::FakePlatform;
pub(crate) use install::{InstallError, Package};

const SLOTS: [(TrackerSlot, TrackerRole); 3] = [
    (TrackerSlot::Hip, TrackerRole::Hip),
    (TrackerSlot::LeftFoot, TrackerRole::LeftFoot),
    (TrackerSlot::RightFoot, TrackerRole::RightFoot),
];
type Positions = [Option<[f32; 3]>; 3];

#[derive(Default)]
struct Received {
    time: Option<HostTime>,
    version: Option<u32>,
    devices: [Option<HostTime>; 3],
    echo: Option<(HostTime, Positions)>,
    session: Option<u64>,
}

pub(crate) struct Link {
    receiver: Option<tokio::net::UdpSocket>,
    sender: Option<UdpSocket>,
    destination: SocketAddrV4,
    session: u64,
    enabled: AtomicBool,
    received: Mutex<Received>,
}

impl Link {
    pub(crate) fn bind(config: &Config) -> Arc<Self> {
        let pair = (|| {
            let sender = UdpSocket::bind(SocketAddrV4::new(
                Ipv4Addr::LOCALHOST,
                config.steamvr_app_port,
            ))?;
            sender.set_nonblocking(true)?;
            let receiver = tokio::net::UdpSocket::from_std(sender.try_clone()?)?;
            std::io::Result::Ok((receiver, sender))
        })();
        let (receiver, sender) = pair.map_or((None, None), |(rx, tx)| (Some(rx), Some(tx)));
        Arc::new(Self {
            receiver,
            sender,
            destination: SocketAddrV4::new(Ipv4Addr::LOCALHOST, config.steamvr_driver_port),
            session: RandomState::new().hash_one(std::process::id()).max(1),
            enabled: AtomicBool::new(config.vr_source == VrSource::Steamvr),
            received: Mutex::default(),
        })
    }

    pub(crate) async fn receive(&self, control: Control, demo: bool) {
        let Some(socket) = &self.receiver else { return };
        let mut sequence = SequenceGuard::default();
        // Extra byte detects truncation on platforms that do not report an error.
        let mut bytes = [0; MAX_DATAGRAM + 1];
        while !control.stop.load(Ordering::Acquire) {
            let (size, addr) = match socket.recv_from(&mut bytes).await {
                Ok(packet) => packet,
                // Windows may report oversized datagrams or ICMP port errors.
                Err(_) => {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                    continue;
                }
            };
            if !addr.ip().is_loopback() {
                continue;
            }
            let Ok(Message::Device(frame)) = decode(&bytes[..size]) else {
                continue;
            };
            if (frame.ack_session != 0 && frame.ack_session != self.session)
                || !sequence.accept(frame.session, frame.seq)
            {
                continue;
            }
            let samples = self.record(frame, HostClock::now());
            if !demo && self.enabled.load(Ordering::Acquire) {
                for sample in samples.into_iter().flatten() {
                    let _ = control
                        .input
                        .try_send(Input::Vr(Some(VrSource::Steamvr), sample));
                }
            }
        }
    }

    fn record(&self, frame: DeviceFrame, now: HostTime) -> [Option<VrPoseSample>; 3] {
        let mut samples = [None; 3];
        for Entry {
            slot,
            quality,
            pose,
        } in frame.devices
        {
            if let Some(pose) = pose.filter(|_| quality != Quality::Lost) {
                let [x, y, z, w] = pose.rotation.map(f64::from);
                samples[slot as usize] = Some(VrPoseSample {
                    device: match slot {
                        DeviceSlot::Head => VrDevice::Head,
                        DeviceSlot::LeftHand => VrDevice::LeftWrist,
                        DeviceSlot::RightHand => VrDevice::RightWrist,
                    },
                    pose: Pose3 {
                        position: pose.position.map(f64::from).into(),
                        rotation: Quat::new_normalize(nalgebra::Quaternion::new(w, x, y, z)),
                    },
                    received_at: now,
                });
            }
        }
        let mut positions = [None; 3];
        if frame.ack_session == self.session {
            for entry in frame.echoes {
                if let Some(slot) = positions.get_mut(entry.slot as usize)
                    && entry.quality != Quality::Lost
                {
                    *slot = entry.pose.map(|pose| pose.position);
                }
            }
        }
        let mut rx = self.received.lock().unwrap_or_else(|err| err.into_inner());
        rx.time = Some(now);
        rx.version = Some(frame.driver_version);
        rx.devices = samples.map(|sample| sample.map(|sample| sample.received_at));
        // Preserve the latest matchable echo if the next frame invalidates it.
        if positions.iter().any(Option::is_some) || rx.session != Some(frame.session) {
            rx.echo = Some((now, positions));
        }
        rx.session = Some(frame.session);
        samples
    }

    #[cfg(test)]
    pub(crate) fn addr(&self) -> std::net::SocketAddr {
        self.sender.as_ref().unwrap().local_addr().unwrap()
    }
}

pub(crate) const OBSERVATIONS_UNAVAILABLE: &str = "observations_unavailable";

pub(crate) struct Output {
    link: Arc<Link>,
    package: Arc<Package>,
    rate_hz: u16,
    seq: u32,
    last_invalid: Option<HostTime>,
    sending: bool,
    running: bool,
    gate: Option<&'static str>,
    observed: bool,
    driver_session: Option<u64>,
    echo: EchoCheck,
}

impl Output {
    pub(crate) fn new(link: Arc<Link>, package: Arc<Package>, config: &Config) -> Self {
        Self {
            link,
            package,
            rate_hz: config.output_rate_hz,
            seq: 0,
            last_invalid: None,
            sending: false,
            running: true,
            gate: Some("vr_not_available"),
            observed: false,
            driver_session: None,
            echo: EchoCheck::default(),
        }
    }

    pub(crate) fn set_enabled(&mut self, enabled: bool, now: HostTime) {
        if self.link.enabled.swap(enabled, Ordering::AcqRel) == enabled {
            return;
        }
        if !enabled {
            self.send(now, None);
        }
        self.sending = false;
        self.echo = EchoCheck::default();
    }

    pub(crate) fn step(
        &mut self,
        now: HostTime,
        running: bool,
        gate: Option<&'static str>,
        trackers: &[TrackerPose],
    ) {
        let (connected, session, echo) = {
            let mut rx = self
                .link
                .received
                .lock()
                .unwrap_or_else(|err| err.into_inner());
            (fresh(now, rx.time), rx.session, rx.echo.take())
        };
        if session != self.driver_session {
            self.driver_session = session;
            self.echo = EchoCheck::default();
        }
        let enabled = self.link.enabled.load(Ordering::Acquire);
        if enabled {
            self.echo.update(
                now,
                echo,
                self.rate_hz,
                self.sending && running && gate.is_none(),
            );
        }
        let entries =
            SLOTS.map(|(slot, role)| tracker_entry(slot, trackers.iter().find(|p| p.role == role)));
        self.running = running;
        self.gate = gate;
        self.observed = entries.iter().any(|e| e.pose.is_some());
        if enabled {
            let package = self.package.status(connected);
            let send = self.disabled_reason(enabled, connected, package).is_none();
            self.send(now, send.then_some(entries));
        }
    }

    fn disabled_reason(
        &self,
        enabled: bool,
        connected: bool,
        package: install::Status,
    ) -> Option<&'static str> {
        if !enabled {
            Some("disabled")
        } else if !self.running {
            Some("emergency_stop")
        } else if !package.found {
            Some("steamvr_not_found")
        } else if !package.installed {
            Some("not_installed")
        } else if !package.registered {
            Some("not_registered")
        } else if package.restart_required {
            Some("restart_required")
        } else if !connected {
            Some("driver_not_connected")
        } else if let Some(reason) = self.gate.filter(|r| *r != OBSERVATIONS_UNAVAILABLE) {
            Some(reason)
        } else if self.echo.mismatch {
            Some("space_mismatch")
        } else if self.gate.is_some() || !self.observed {
            Some(OBSERVATIONS_UNAVAILABLE)
        } else {
            None
        }
    }

    pub(crate) fn invalidate(&mut self, now: HostTime) {
        if self.link.enabled.load(Ordering::Acquire) {
            self.send(now, None);
        }
    }

    pub(crate) fn is_sending(&self) -> bool {
        self.sending
    }

    fn send(&mut self, now: HostTime, entries: Option<[Entry<TrackerSlot>; 3]>) {
        let valid = entries.is_some();
        self.sending = false;
        let Some(socket) = &self.link.sender else {
            return;
        };
        if !valid {
            if self.last_invalid.is_some_and(|t| now.secs_since(t) < 0.1) {
                return;
            }
            self.last_invalid = Some(now);
        }
        let entries = entries.unwrap_or_else(|| SLOTS.map(|(slot, _)| tracker_entry(slot, None)));
        let positions = entries.map(|entry| entry.pose.map(|pose| pose.position));
        let frame = Message::Tracker(TrackerFrame {
            session: self.link.session,
            seq: self.seq,
            trackers: entries.into(),
        });
        self.seq = self.seq.wrapping_add(1);
        let mut bytes = Vec::new();
        if encode(&frame, &mut bytes).is_ok()
            && socket.send_to(&bytes, self.link.destination).is_ok()
        {
            self.sending = valid;
            if valid {
                self.echo.sent.push_back((now, positions));
            }
        }
    }

    pub(crate) fn status(&self, now: HostTime) -> Value {
        let rx = self
            .link
            .received
            .lock()
            .unwrap_or_else(|err| err.into_inner());
        let connected = fresh(now, rx.time);
        let package = self.package.status(connected);
        let enabled = self.link.enabled.load(Ordering::Acquire);
        let reason = self
            .disabled_reason(enabled, connected, package)
            .or_else(|| (!self.sending).then_some(OBSERVATIONS_UNAVAILABLE));
        let age = |index: usize| {
            rx.devices[index]
                .filter(|&t| fresh(now, Some(t)))
                .map(|t| now.secs_since(t).max(0.0) * 1000.0)
        };
        json!({
            "enabled": enabled,
            "installed": package.installed,
            "registered": package.registered,
            "steamvr_found": package.found,
            "steamvr_running": package.running,
            "restart_required": package.restart_required,
            "driver_connected": connected,
            "driver_version": rx.version.filter(|_| connected),
            "device_age_ms": {"head": age(0), "left_hand": age(1), "right_hand": age(2)},
            "echo_error_mm": self.echo.error_mm,
            "sending": reason.is_none(),
            "rate_hz": self.rate_hz,
            "disabled_reason": reason,
            "last_error": if self.link.sender.is_none() { Some("bind_failed") } else { package.last_error },
        })
    }
}

fn fresh(now: HostTime, time: Option<HostTime>) -> bool {
    // The receiver can record a frame after the engine has sampled the tick time.
    time.is_some_and(|t| now.secs_since(t) <= 1.0)
}

fn tracker_entry(slot: TrackerSlot, tracker: Option<&TrackerPose>) -> Entry<TrackerSlot> {
    let pair = tracker.and_then(|p| {
        let quality = match (p.quality, p.rotation_quality) {
            (TrackingQuality::Lost, _) | (_, TrackingQuality::Lost) => return None,
            (TrackingQuality::Good, TrackingQuality::Good) => Quality::Good,
            _ => Quality::Degraded,
        };
        let pose = Pose {
            position: [
                p.pose.position.x as f32,
                p.pose.position.y as f32,
                p.pose.position.z as f32,
            ],
            rotation: [
                p.pose.rotation.i as f32,
                p.pose.rotation.j as f32,
                p.pose.rotation.k as f32,
                p.pose.rotation.w as f32,
            ],
        };
        let norm_squared: f32 = pose.rotation.iter().map(|v| v * v).sum();
        (pose
            .position
            .iter()
            .all(|v| v.abs() <= mocap_steamvr_link::MAX_ABS_POSITION_M)
            && (0.98..=1.02).contains(&norm_squared))
        .then_some((quality, pose))
    });
    Entry {
        slot,
        quality: pair.map_or(Quality::Lost, |(quality, _)| quality),
        pose: pair.map(|(_, pose)| pose),
    }
}

#[derive(Default)]
struct EchoCheck {
    sent: VecDeque<(HostTime, Positions)>,
    samples: [VecDeque<(HostTime, f64)>; 3],
    last_match: Positions,
    reference: Positions,
    error_mm: Option<f64>,
    high_since: Option<HostTime>,
    mismatch: bool,
}

impl EchoCheck {
    fn update(
        &mut self,
        now: HostTime,
        echo: Option<(HostTime, Positions)>,
        rate_hz: u16,
        sending: bool,
    ) {
        while self
            .sent
            .front()
            .is_some_and(|(t, _)| now.secs_since(*t) > 0.5)
        {
            self.sent.pop_front();
        }
        if let Some((received, poses)) = echo {
            let target = HostTime(received.0 - 1_000_000_000 / i64::from(rate_hz));
            let sent = if self.mismatch {
                Some(self.reference)
            } else {
                self.sent
                    .iter()
                    .filter(|(t, _)| *t <= received && t.0.abs_diff(target.0) <= 50_000_000)
                    .min_by_key(|(t, _)| t.0.abs_diff(target.0))
                    .map(|(_, poses)| *poses)
            };
            if let Some(sent) = sent {
                for (i, (expected, actual)) in sent.into_iter().zip(poses).enumerate() {
                    if let (Some(expected), Some(actual)) = (expected, actual) {
                        self.last_match[i] = Some(expected);
                        let mm = (0..3)
                            .map(|axis| f64::from(expected[axis] - actual[axis]).powi(2))
                            .sum::<f64>()
                            .sqrt()
                            * 1000.0;
                        self.samples[i].push_back((received, mm));
                    }
                }
            }
        }
        self.error_mm = self
            .samples
            .iter_mut()
            .filter_map(|samples| {
                while samples
                    .front()
                    .is_some_and(|(t, _)| now.secs_since(*t) > 1.0)
                {
                    samples.pop_front();
                }
                let mut errors: Vec<_> = samples.iter().map(|(_, mm)| *mm).collect();
                let n = errors.len();
                if n == 0 {
                    return None;
                }
                errors.sort_unstable_by(f64::total_cmp);
                Some((errors[(n - 1) / 2] + errors[n / 2]) * 0.5)
            })
            .max_by(f64::total_cmp);
        // This checks the driver ↔ SteamVR round trip, including runtime changes
        // to tracker poses. It cannot validate camera calibration or physical alignment.
        if self.mismatch {
            if self.error_mm.is_some_and(|mm| mm < 20.0) {
                self.mismatch = false;
                self.high_since = None;
                self.sent.clear();
            }
        } else if sending && self.error_mm.is_some_and(|mm| mm > 50.0) {
            let since = *self.high_since.get_or_insert(now);
            if now.secs_since(since) > 1.0 {
                self.reference = self.last_match;
                self.mismatch = true;
            }
        } else {
            self.high_since = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::Directory;
    use mocap_core::{TrackingMode, Vec3};

    #[tokio::test]
    async fn loopback_tracker_frames_and_echo_hysteresis() {
        let directory = Directory::new();
        let fake = FakePlatform::new(&directory.0);
        let driver = UdpSocket::bind("127.0.0.1:0").unwrap();
        driver
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let config = Config {
            data_dir: directory.0.join("app"),
            vr_source: VrSource::Steamvr,
            steamvr_app_port: 0,
            steamvr_driver_port: driver.local_addr().unwrap().port(),
            ..Default::default()
        };
        fake.write_dll(b"driver");
        let package = fake.package(&config);
        package.change(true).unwrap();
        let link = Link::bind(&config);
        let mut output = Output::new(link.clone(), package, &config);
        let echo = |time, error_m: Option<f32>| {
            let frame = DeviceFrame {
                session: 6,
                seq: (time / 20_000_000) as u32,
                ack_session: link.session,
                driver_version: 1,
                driver_time_ns: 0,
                devices: vec![],
                echoes: vec![Entry {
                    slot: TrackerSlot::Hip,
                    quality: Quality::Good,
                    pose: error_m.map(|x| Pose {
                        position: [0.3 + x, 0.8, -0.2],
                        ..Pose::IDENTITY
                    }),
                }],
            };
            let mut bytes = Vec::new();
            encode(&Message::Device(frame), &mut bytes).unwrap();
            // Read and time-stamp a real loopback datagram on the test clock.
            driver.send_to(&bytes, link.addr()).unwrap();
            let link = &link;
            async move {
                let mut bytes = [0; MAX_DATAGRAM];
                let (size, _) = link
                    .receiver
                    .as_ref()
                    .unwrap()
                    .recv_from(&mut bytes)
                    .await
                    .unwrap();
                let Message::Device(frame) = decode(&bytes[..size]).unwrap() else {
                    panic!("expected DeviceFrame");
                };
                link.record(frame, HostTime(time));
            }
        };
        let read = || {
            let mut bytes = [0; MAX_DATAGRAM];
            let (size, source) = driver.recv_from(&mut bytes).unwrap();
            assert_eq!(source, link.addr());
            let Message::Tracker(frame) = decode(&bytes[..size]).unwrap() else {
                panic!("expected TrackerFrame");
            };
            assert_eq!(frame.session, link.session);
            frame.trackers
        };
        let hip = TrackerPose {
            role: TrackerRole::Hip,
            pose: Pose3 {
                position: Vec3::new(0.3, 0.8, -0.2),
                rotation: Quat::identity(),
            },
            quality: TrackingQuality::Good,
            rotation_quality: TrackingQuality::Good,
            mode: TrackingMode::MultiView,
            time: HostTime(0),
            observation_age_s: 0.0,
        };
        let trackers = [
            hip,
            TrackerPose {
                role: TrackerRole::LeftFoot,
                rotation_quality: TrackingQuality::Lost,
                ..hip
            },
        ];
        echo(0, None).await;
        output.step(HostTime(0), true, Some("alignment_required"), &trackers);
        assert!(read().iter().all(|e| e.pose.is_none()));
        output.step(
            HostTime(50_000_000),
            true,
            Some("alignment_required"),
            &trackers,
        );
        assert_eq!(output.seq, 1, "invalid packets are limited to 10 Hz");

        for tick in 5..75 {
            let now = tick * 20_000_000;
            echo(now, Some(0.1)).await;
            let seq = output.seq;
            output.step(HostTime(now), true, None, &trackers);
            if seq != output.seq {
                let entries = read();
                if output.sending {
                    assert_eq!(entries[0].pose.unwrap().position, [0.3, 0.8, -0.2]);
                    assert!(entries[1..].iter().all(|e| e.pose.is_none()));
                } else {
                    assert!(entries.iter().all(|e| e.pose.is_none()));
                }
            }
        }
        let status = output.status(HostTime(1_480_000_000));
        assert_eq!(status["disabled_reason"], "space_mismatch");
        assert!(status["echo_error_mm"].as_f64().unwrap() > 50.0);
        assert_eq!(status["sending"], false);

        for tick in 75..140 {
            let now = tick * 20_000_000;
            echo(now, Some(0.0)).await;
            let seq = output.seq;
            output.step(HostTime(now), true, None, &trackers);
            if seq != output.seq {
                let _ = read();
            }
        }
        let status = output.status(HostTime(2_780_000_000));
        assert!(status["disabled_reason"].is_null());
        assert!(status["echo_error_mm"].as_f64().unwrap() < 20.0);
        assert_eq!(status["sending"], true);
    }
}
