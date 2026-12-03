//! Optional, bounded VMC output. No pose data is logged or persisted.
use crate::{Config, Error, Result};
use mocap_body_fusion::JointPose;
use mocap_calibration::vr_alignment::RigidTransform;
use mocap_core::{HandEstimate, HandSide, HeadEstimate, HostTime, JOINT_COUNT, Quat, Vec3};
use mocap_privacy_policy::{AddressClass, Destination, Policy, Purpose, classify};
use mocap_vmc_out::{
    AuthorizedDestination, Bone, BonePose, BoneSource, CalibrationState, HumanoidFrame,
    HumanoidSolver, NormalizedRest, VmcSink, VrOverrides,
};
use serde::{Deserialize, Serialize};
use std::{net::SocketAddr, time::Instant};

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Settings {
    pub enabled: bool,
    pub target: SocketAddr,
    pub idle_unseen: bool,
}
impl From<&Config> for Settings {
    fn from(c: &Config) -> Self {
        Self {
            enabled: c.vmc_enabled,
            target: c.vmc_target,
            idle_unseen: c.vmc_idle_unseen,
        }
    }
}
impl Settings {
    pub fn validate(self) -> Result<()> {
        if self.target.port() == 0
            || !matches!(
                classify(self.target.ip()),
                AddressClass::Loopback | AddressClass::PrivateLan | AddressClass::UniqueLocalV6
            )
        {
            return Err(Error::Invalid(
                "VMC宛先はloopbackかプライベートLANを指定してください",
            ));
        }
        Ok(())
    }
}

pub(crate) struct Output {
    settings: Settings,
    sink: Option<VmcSink>,
    solver: HumanoidSolver,
    idle: Idle,
    origin: Instant,
    last_send: Option<HostTime>,
    rate_start: HostTime,
    rate_frames: u32,
    rate_hz: f64,
    bones_sent: usize,
    reason: Option<&'static str>,
}
pub(crate) struct Input<'a> {
    pub now: HostTime,
    pub running: bool,
    pub world: bool,
    pub transform: Option<RigidTransform>,
    pub joints: &'a [JointPose; JOINT_COUNT],
    pub head: Option<HeadEstimate>,
    pub hands: [Option<HandEstimate>; 2],
    pub vr: Option<&'a VrOverrides>,
}
impl Output {
    pub fn new(config: &Config) -> Self {
        let mut output = Self {
            settings: config.into(),
            sink: None,
            solver: HumanoidSolver::default(),
            idle: Idle::default(),
            origin: Instant::now(),
            last_send: None,
            rate_start: HostTime(0),
            rate_frames: 0,
            rate_hz: 0.,
            bones_sent: 0,
            reason: Some("disabled"),
        };
        // LAN approval is deliberately session-only; configuration/CLI cannot grant it.
        if config.vmc_target.ip().is_loopback() && config.vmc_enabled {
            output.sink = VmcSink::loopback(config.vmc_target, 60).ok();
        }
        output
    }
    pub fn settings(&self) -> Settings {
        self.settings
    }

    pub fn configure(&mut self, config: &mut Config, settings: Settings) -> Result<()> {
        settings.validate()?;
        let sink = if !settings.enabled {
            None
        } else if settings.target.ip().is_loopback() {
            Some(
                VmcSink::loopback(settings.target, 60)
                    .map_err(|_| Error::Invalid("VMC送信を準備できません"))?,
            )
        } else {
            let mut policy = Policy::default();
            policy
                .approve_vmc_output(settings.target)
                .map_err(|_| Error::Invalid("VMC宛先を承認できません"))?;
            let token = AuthorizedDestination::new(
                &policy,
                Destination {
                    addr: settings.target,
                    peer: None,
                    purpose: Purpose::VmcOutput,
                },
            )
            .map_err(|_| Error::Invalid("VMC宛先を承認できません"))?;
            let ip = crate::route_local_ip(settings.target)?;
            Some(
                VmcSink::approved(SocketAddr::new(ip, 0), token, 60)
                    .map_err(|_| Error::Invalid("VMC送信を準備できません"))?,
            )
        };
        let mut next = config.clone();
        next.vmc_enabled = settings.enabled;
        next.vmc_target = settings.target;
        next.vmc_idle_unseen = settings.idle_unseen;
        next.save()?;
        *config = next;
        self.settings = settings;
        self.sink = sink;
        self.solver.reset();
        self.idle = Idle::default();
        self.last_send = None;
        self.reason = Some(if settings.enabled {
            "no_pose"
        } else {
            "disabled"
        });
        Ok(())
    }

    pub fn step(&mut self, input: Input<'_>) {
        let Input {
            now,
            running,
            world,
            transform,
            joints,
            mut head,
            mut hands,
            vr,
        } = input;
        self.reason = if !running {
            Some("emergency_stop")
        } else if !self.settings.enabled {
            Some("disabled")
        } else if !world {
            Some("no_calibration")
        } else if self.sink.is_none() {
            Some("target_denied")
        } else {
            None
        };
        if self.reason.is_some() {
            self.last_send = None;
            self.rate_frames = 0;
            self.rate_hz = 0.;
            self.bones_sent = 0;
            self.idle = Idle::default();
            return;
        }
        let mut aligned = *joints;
        if let Some(t) = transform {
            for joint in &mut aligned {
                joint.position = joint.position.map(|p| t.rotation * p + t.translation);
            }
            if let Some(h) = &mut head {
                h.rotation = t.rotation * h.rotation;
            }
            for hand in hands.iter_mut().flatten() {
                for point in &mut hand.points {
                    *point = point.map(|p| t.rotation * p + t.translation);
                }
            }
        }
        let mut frame = self
            .solver
            .solve_details(&aligned, vr, head.as_ref(), &hands);
        if self.settings.idle_unseen {
            self.idle.apply(&mut frame, now);
        }
        if frame.bones.is_empty() {
            self.reason = Some("no_pose");
            self.last_send = None;
            self.bones_sent = 0;
            self.rate_hz = 0.;
            return;
        }
        frame.status.loaded = true;
        frame.status.calibration = CalibrationState::Calibrated;
        frame.status.tracking = true;
        match self
            .sink
            .as_mut()
            .map(|s| s.send(&frame, self.origin.elapsed().as_secs_f32()))
        {
            Some(Ok(n)) if n > 0 => {
                self.last_send = Some(now);
                self.bones_sent = frame.bones.len();
                if self.rate_frames == 0 {
                    self.rate_start = now;
                }
                self.rate_frames += 1;
                let elapsed = now.secs_since(self.rate_start);
                if elapsed >= 1. {
                    self.rate_hz = f64::from(self.rate_frames.saturating_sub(1)) / elapsed;
                    self.rate_start = now;
                    self.rate_frames = 1;
                }
            }
            Some(Ok(_)) => {}
            _ => {
                self.reason = Some("send_failed");
                self.last_send = None;
                self.bones_sent = 0;
                self.rate_hz = 0.;
            }
        }
    }
    pub fn status(&self, now: HostTime) -> serde_json::Value {
        serde_json::json!({"enabled":self.settings.enabled,"target":self.settings.target,"idle_unseen":self.settings.idle_unseen,
            "sending":self.reason.is_none() && self.last_send.is_some_and(|t| (0. ..=0.15).contains(&now.secs_since(t))),
            "rate_hz":self.rate_hz,"bones_sent":self.bones_sent,"disabled_reason":self.reason})
    }
}

struct Idle {
    lost_since: [Option<HostTime>; 6],
    last: [Option<BonePose>; 48],
    tick: Option<HostTime>,
}
impl Default for Idle {
    fn default() -> Self {
        Self {
            lost_since: [None; 6],
            last: [None; 48],
            tick: None,
        }
    }
}
fn region(b: Bone) -> usize {
    if let Some((side, _, _)) = b.finger() {
        return if side == HandSide::Left { 2 } else { 3 };
    }
    use Bone::*;
    match b {
        Head | Neck => 0,
        Hips | Spine | Chest | UpperChest => 1,
        LeftUpperArm | LeftLowerArm | LeftHand => 2,
        RightUpperArm | RightLowerArm | RightHand => 3,
        LeftUpperLeg | LeftLowerLeg | LeftFoot => 4,
        RightUpperLeg | RightLowerLeg | RightFoot => 5,
        _ => unreachable!("finger handled above"),
    }
}
fn standing(b: Bone) -> Quat {
    // The normalized T-pose has horizontal arms; all other local rest rotations are identity.
    match b {
        Bone::LeftUpperArm => Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::FRAC_PI_2),
        Bone::RightUpperArm => Quat::from_axis_angle(&Vec3::z_axis(), -std::f64::consts::FRAC_PI_2),
        _ => Quat::identity(),
    }
}
impl Idle {
    fn apply(&mut self, frame: &mut HumanoidFrame, now: HostTime) {
        let previous = self.tick.replace(now).unwrap_or(now);
        let mut present = [false; 6];
        let mut bones = [false; 48];
        for p in &frame.bones {
            present[region(p.bone)] = true;
            bones[p.bone as usize] = true;
            self.last[p.bone as usize] = Some(*p);
        }
        for (r, seen) in present.into_iter().enumerate() {
            if seen {
                self.lost_since[r] = None;
            } else {
                self.lost_since[r].get_or_insert(now);
            }
        }
        let rest = NormalizedRest::default();
        for b in Bone::ALL {
            if bones[b as usize] {
                continue;
            }
            let Some(since) = self.lost_since[region(b)] else {
                continue;
            };
            if now.secs_since(since) <= 2. {
                continue;
            }
            let active_start = HostTime(previous.0.max(since.0.saturating_add(2_000_000_000)));
            // ~95% of the transition completes in 0.5 s, independent of frame rate.
            let blend = 1. - (-now.secs_since(active_start).max(0.) / (0.5 / 3.)).exp();
            let p = self.last[b as usize].get_or_insert(BonePose {
                bone: b,
                position: rest.positions[b as usize],
                rotation: standing(b),
                source: BoneSource::Inferred,
            });
            p.rotation = p.rotation.slerp(&standing(b), blend);
            p.source = BoneSource::Inferred;
            frame.bones.push(*p);
        }
        frame.bones.sort_by_key(|p| p.bone);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{Joint, TrackingMode, TrackingQuality};
    use std::{net::UdpSocket, time::Duration};

    fn joints() -> [JointPose; JOINT_COUNT] {
        let positions = [
            (Joint::LeftHip, Vec3::new(-0.15, 0.9, 0.)),
            (Joint::RightHip, Vec3::new(0.15, 0.9, 0.)),
            (Joint::LeftShoulder, Vec3::new(-0.2, 1.4, 0.)),
            (Joint::RightShoulder, Vec3::new(0.2, 1.4, 0.)),
            (Joint::LeftElbow, Vec3::new(-0.2, 1.1, 0.)),
            (Joint::LeftWrist, Vec3::new(-0.2, 0.85, 0.)),
        ];
        std::array::from_fn(|i| {
            let joint = Joint::ALL[i];
            let position = positions
                .iter()
                .find_map(|(j, p)| (*j == joint).then_some(*p));
            JointPose {
                joint,
                position,
                quality: if position.is_some() {
                    TrackingQuality::Degraded
                } else {
                    TrackingQuality::Lost
                },
                mode: TrackingMode::Inferred,
                observation_time: Some(HostTime(0)),
                reprojection_error_px: 0.,
                views: 1,
            }
        })
    }

    #[test]
    fn aligned_head_and_palm_use_the_same_transform_as_body() {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.set_nonblocking(true).unwrap();
        let mut output = Output::new(&Config {
            vmc_enabled: true,
            vmc_target: socket.local_addr().unwrap(),
            ..Default::default()
        });
        let mut j = joints();
        // A complete measured torso and a lateral left arm establish normalized T-pose bases.
        for p in &mut j {
            p.quality = TrackingQuality::Good;
            p.mode = TrackingMode::MultiView;
        }
        j[7].position = Some(Vec3::new(-0.5, 1.4, 0.));
        j[9].position = Some(Vec3::new(-0.75, 1.4, 0.));
        let q = Quat::from_euler_angles(0.2, -0.3, 0.15);
        let mut points = [None; 21];
        let wrist = j[9].position.unwrap();
        for (i, p) in [
            (0, Vec3::zeros()),
            (5, Vec3::new(-0.08, 0., -0.03)),
            (9, Vec3::new(-0.08, 0., 0.)),
            (17, Vec3::new(-0.08, 0., 0.04)),
        ] {
            points[i] = Some(wrist + q * p);
        }
        output.step(Input {
            now: HostTime(0),
            running: true,
            world: true,
            transform: Some(RigidTransform {
                rotation: Quat::from_euler_angles(-0.4, 0.7, 0.1),
                translation: Vec3::new(2., 1., -3.),
            }),
            joints: &j,
            head: Some(HeadEstimate {
                rotation: q,
                source: mocap_core::HeadSource::Face,
                quality: TrackingQuality::Good,
                mode: TrackingMode::Monocular,
                time: HostTime(0),
                observation_age_s: 0.,
            }),
            hands: [
                Some(HandEstimate {
                    side: HandSide::Left,
                    points,
                    quality: TrackingQuality::Good,
                    mode: TrackingMode::MultiView,
                    time: HostTime(0),
                    observation_age_s: 0.,
                }),
                None,
            ],
            vr: None,
        });
        let mut rotations = std::collections::BTreeMap::new();
        let mut packet = [0; 2048];
        while let Ok(n) = socket.recv(&mut packet) {
            let (_, rosc::OscPacket::Bundle(bundle)) =
                rosc::decoder::decode_udp(&packet[..n]).unwrap()
            else {
                panic!("bundle");
            };
            for p in bundle.content {
                if let rosc::OscPacket::Message(m) = p
                    && m.addr == "/VMC/Ext/Bone/Pos"
                {
                    let rosc::OscType::String(name) = &m.args[0] else {
                        panic!("bone name");
                    };
                    let f = |i: usize| {
                        if let rosc::OscType::Float(v) = m.args[i] {
                            f64::from(v)
                        } else {
                            panic!("float");
                        }
                    };
                    rotations.insert(
                        name.clone(),
                        Quat::new_normalize(nalgebra::Quaternion::new(f(7), f(4), f(5), f(6))),
                    );
                }
            }
        }
        let expected = mocap_vmc_out::coords::reflect_rotation(q);
        assert!((rotations["Neck"] * rotations["Head"]).angle_to(&expected) < 1e-6);
        assert!(rotations["LeftHand"].angle_to(&expected) < 1e-6);
    }
    #[test]
    fn partial_inferred_output_omits_legs_and_stops() {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.set_nonblocking(true).unwrap();
        let config = Config {
            vmc_enabled: true,
            vmc_target: socket.local_addr().unwrap(),
            ..Default::default()
        };
        let mut output = Output::new(&config);
        output.step(Input {
            now: HostTime(0),
            running: true,
            world: true,
            transform: Some(RigidTransform {
                rotation: Quat::identity(),
                translation: Vec3::new(2., 0., 3.),
            }),
            joints: &joints(),
            head: None,
            hands: [None, None],
            vr: None,
        });
        assert_eq!(output.status(HostTime(0))["sending"], true);
        let mut packet = [0; 2048];
        let mut received = Vec::new();
        while let Ok(n) = socket.recv(&mut packet) {
            let (_, decoded) = rosc::decoder::decode_udp(&packet[..n]).unwrap();
            if let rosc::OscPacket::Bundle(bundle) = decoded {
                for message in bundle.content {
                    if let rosc::OscPacket::Message(message) = message
                        && message.addr == "/VMC/Ext/Root/Pos"
                    {
                        assert_eq!(message.args[1], rosc::OscType::Float(2.));
                        assert_eq!(message.args[3], rosc::OscType::Float(-3.));
                    }
                }
            }
            received.extend_from_slice(&packet[..n]);
        }
        assert!(
            received
                .windows(b"/VMC/Ext/Root/Pos".len())
                .any(|w| w == b"/VMC/Ext/Root/Pos")
        );
        assert!(
            received
                .windows(b"LeftUpperArm".len())
                .any(|w| w == b"LeftUpperArm")
        );
        assert!(
            !received
                .windows(b"LeftUpperLeg".len())
                .any(|w| w == b"LeftUpperLeg")
        );
        output.step(Input {
            now: HostTime(100_000_000),
            running: false,
            world: true,
            transform: None,
            joints: &joints(),
            head: None,
            hands: [None, None],
            vr: None,
        });
        assert_eq!(
            output.status(HostTime(100_000_000))["disabled_reason"],
            "emergency_stop"
        );
        assert!(socket.recv(&mut packet).is_err());
        output.step(Input {
            now: HostTime(200_000_000),
            running: true,
            world: false,
            transform: None,
            joints: &joints(),
            head: None,
            hands: [None, None],
            vr: None,
        });
        assert_eq!(
            output.status(HostTime(200_000_000))["disabled_reason"],
            "no_calibration"
        );
        let mut denied = Output::new(&Config {
            vmc_enabled: true,
            vmc_target: "10.0.0.1:39539".parse().unwrap(),
            ..Default::default()
        });
        denied.step(Input {
            now: HostTime(0),
            running: true,
            world: true,
            transform: None,
            joints: &joints(),
            head: None,
            hands: [None, None],
            vr: None,
        });
        assert_eq!(
            denied.status(HostTime(0))["disabled_reason"],
            "target_denied"
        );
    }
    fn idle_rotation(hz: u32) -> Quat {
        let mut idle = Idle::default();
        let mut first = HumanoidFrame::default();
        first.bones.push(BonePose {
            bone: Bone::LeftUpperArm,
            position: Vec3::zeros(),
            rotation: Quat::identity(),
            source: BoneSource::Measured,
        });
        idle.apply(&mut first, HostTime(0));
        idle.apply(&mut HumanoidFrame::default(), HostTime(100_000_000));
        let mut frame = HumanoidFrame::default();
        for i in 1..=3 * hz {
            frame = HumanoidFrame::default();
            let time = HostTime(100_000_000 + (f64::from(i) / f64::from(hz) * 1e9).round() as i64);
            idle.apply(&mut frame, time);
            if time.0 <= 2_100_000_000 {
                assert!(!frame.bones.iter().any(|p| p.bone == Bone::LeftUpperArm));
            }
        }
        frame
            .bones
            .iter()
            .find(|p| p.bone == Bone::LeftUpperArm)
            .unwrap()
            .rotation
    }
    #[test]
    fn standing_after_two_second_loss_is_frame_rate_independent() {
        let a = idle_rotation(30);
        assert!(a.angle_to(&idle_rotation(120)) < 1e-8);
        assert!(a.angle_to(&standing(Bone::LeftUpperArm)) < 0.005);
    }

    async fn request(
        addr: SocketAddr,
        method: &str,
        path: &str,
        body: serde_json::Value,
        origin: bool,
    ) -> (u16, serde_json::Value) {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let mut stream = tokio::net::TcpStream::connect(addr).await.unwrap();
        let bytes = if method == "GET" {
            Vec::new()
        } else {
            serde_json::to_vec(&body).unwrap()
        };
        let origin = if origin {
            format!("Origin: http://{addr}\r\n")
        } else {
            String::new()
        };
        let head = format!(
            "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nX-Mocap-Admin: 1\r\n{origin}Content-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            bytes.len()
        );
        stream.write_all(head.as_bytes()).await.unwrap();
        stream.write_all(&bytes).await.unwrap();
        let mut response = Vec::new();
        tokio::time::timeout(Duration::from_secs(10), stream.read_to_end(&mut response))
            .await
            .unwrap()
            .unwrap();
        let end = response.windows(4).position(|p| p == b"\r\n\r\n").unwrap();
        let header = String::from_utf8_lossy(&response[..end]);
        (
            header.split_whitespace().nth(1).unwrap().parse().unwrap(),
            serde_json::from_slice(&response[end + 4..]).unwrap_or_default(),
        )
    }
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn demo_engine_http_to_udp_and_emergency_stop() {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.set_nonblocking(true).unwrap();
        let directory =
            std::env::temp_dir().join(format!("mocap-vmc-demo-test-{}", std::process::id()));
        let app = crate::Desktop::start(Config {
            demo: true,
            admin_port: 0,
            data_dir: directory.clone(),
            ..Default::default()
        })
        .await
        .unwrap();
        let endpoint = app.admin_addr;
        let settings = serde_json::json!({"enabled":true,"target":socket.local_addr().unwrap().to_string(),"idle_unseen":false});
        assert_eq!(
            request(
                endpoint,
                "GET",
                "/api/admin/vmc",
                serde_json::Value::Null,
                false
            )
            .await
            .1["enabled"],
            false
        );
        assert_eq!(
            request(endpoint, "PUT", "/api/admin/vmc", settings.clone(), false)
                .await
                .0,
            403
        );
        let invalid =
            serde_json::json!({"enabled":true,"target":"192.0.2.1:39539","idle_unseen":false});
        assert_eq!(
            request(endpoint, "PUT", "/api/admin/vmc", invalid, true)
                .await
                .0,
            400
        );
        assert_eq!(
            request(endpoint, "PUT", "/api/admin/vmc", settings, true)
                .await
                .0,
            200
        );
        assert_eq!(
            request(
                endpoint,
                "POST",
                "/api/admin/demo/calibrate",
                serde_json::json!({}),
                true
            )
            .await
            .0,
            200
        );
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut packet = [0; 2048];
        let (mut root, mut bone) = (false, false);
        while Instant::now() < deadline && !(root && bone) {
            while let Ok(n) = socket.recv(&mut packet) {
                root |= packet[..n]
                    .windows(b"/VMC/Ext/Root/Pos".len())
                    .any(|w| w == b"/VMC/Ext/Root/Pos");
                bone |= packet[..n]
                    .windows(b"/VMC/Ext/Bone/Pos".len())
                    .any(|w| w == b"/VMC/Ext/Bone/Pos");
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(root && bone);
        assert_eq!(
            request(
                endpoint,
                "POST",
                "/api/admin/output",
                serde_json::json!({"enabled":true,"osc_enabled":false}),
                true
            )
            .await
            .0,
            200
        );
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert_eq!(
            request(
                endpoint,
                "GET",
                "/api/admin/status",
                serde_json::Value::Null,
                false
            )
            .await
            .1["vmc"]["sending"],
            true
        );
        assert_eq!(
            request(
                endpoint,
                "POST",
                "/api/admin/output",
                serde_json::json!({"enabled":false}),
                true
            )
            .await
            .0,
            200
        );
        while socket.recv(&mut packet).is_ok() {}
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(socket.recv(&mut packet).is_err());
        let status = request(
            endpoint,
            "GET",
            "/api/admin/status",
            serde_json::Value::Null,
            false,
        )
        .await
        .1;
        assert_eq!(status["vmc"]["sending"], false);
        assert_eq!(status["vmc"]["disabled_reason"], "emergency_stop");
        app.stop().await;
        std::fs::remove_dir_all(directory).unwrap();
    }
}
