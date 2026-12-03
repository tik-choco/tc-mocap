use crate::{DISCLAIMER, SCENARIOS, metrics::*, scenario};
use mocap_body_fusion::{BodyFusion, CameraFusionStats, FusionConfig, FusionOutput};
use mocap_camera_registry::{Event, Registry, RegistryError, State, ValidationEvidence};
use mocap_core::{
    CameraEpoch, CameraKey, CameraModel, ClockId, ClockMapping, HostTime, Joint, Pose3, SessionId,
    TrackerRole, TrackingMode, TrackingQuality,
};
use mocap_protocol::{ProtocolError, RateGuard, SequenceGuard, TimeJumpGuard, pb};
use mocap_synthetic_input::{
    ConfigError,
    faults::{FaultKind, FaultPhase, RawJoint},
    observe::ObservationPacket,
    scenario::{EventKind, ScenarioDescription},
};
use mocap_time_sync::{
    ClockQuality, FourTimestampSample, FrameTimeEstimator, FrameTimestamp, SyncConfig, SyncError,
    TimeSyncEstimator,
};
use mocap_vrchat_bridge::coords;
use std::{collections::BTreeMap, time::Instant};

const ROLES: [TrackerRole; 3] = [
    TrackerRole::Hip,
    TrackerRole::LeftFoot,
    TrackerRole::RightFoot,
];

/// Replay configuration; the rigid transform is specified once before evaluation.
#[derive(Debug, Clone)]
pub struct EvalOptions {
    pub protocol_roundtrip: bool,
    pub fixed_transform: Pose3,
    /// Fusion settings for reproducible policy comparisons; default is production policy.
    pub fusion_config: FusionConfig,
}

impl Default for EvalOptions {
    fn default() -> Self {
        Self {
            protocol_roundtrip: true,
            fixed_transform: Pose3::identity(),
            fusion_config: FusionConfig::default(),
        }
    }
}

/// Invalid fixtures and integration failures are surfaced without payload logging.
#[derive(Debug, thiserror::Error)]
pub enum EvalError {
    #[error("fixture: {0}")]
    Fixture(#[from] ConfigError),
    #[error("registry: {0}")]
    Registry(#[from] RegistryError),
    #[error("clock: {0}")]
    Clock(#[from] SyncError),
    #[error("protocol: {0}")]
    Protocol(#[from] ProtocolError),
    #[error("invalid fixed rigid transform")]
    Transform,
    #[error("fusion rejected camera configuration")]
    Camera,
}

struct CameraState {
    ordinal: usize,
    last_fusion_stats: CameraFusionStats,
    session: SessionId,
    epoch: CameraEpoch,
    clock: Option<ClockId>,
    model: Option<CameraModel>,
    installed: bool,
    sequence: SequenceGuard,
    rate: RateGuard,
    time: TimeJumpGuard,
    last_sync: Option<HostTime>,
    last_frame: Option<HostTime>,
}

impl CameraState {
    fn new() -> Self {
        Self {
            ordinal: 0,
            last_fusion_stats: CameraFusionStats::default(),
            session: SessionId(1),
            epoch: CameraEpoch(1),
            clock: None,
            model: None,
            installed: false,
            sequence: SequenceGuard::default(),
            rate: RateGuard::default(),
            time: TimeJumpGuard::default(),
            last_sync: None,
            last_frame: None,
        }
    }
}

struct Engine {
    fusion: BodyFusion,
    registry: Registry,
    sync: TimeSyncEstimator,
    clocks: FrameTimeEstimator,
    cameras: BTreeMap<CameraKey, CameraState>,
    options: EvalOptions,
    report: Report,
    returned: Option<f64>,
    pending_jump: Option<(String, f64)>,
    exclude_fault_camera: bool,
}

impl Engine {
    fn new(
        name: &str,
        description: &ScenarioDescription,
        options: EvalOptions,
        exclude: bool,
    ) -> Result<Self, EvalError> {
        if !options
            .fixed_transform
            .position
            .iter()
            .chain(options.fixed_transform.rotation.coords.iter())
            .all(|v| v.is_finite())
            || (options.fixed_transform.rotation.norm() - 1.0).abs() > 1e-8
        {
            return Err(EvalError::Transform);
        }
        let mut engine = Self {
            fusion: BodyFusion::new(options.fusion_config.clone()), registry: Registry::default(),
            sync: TimeSyncEstimator::new(SyncConfig { low_rtt_fraction: 1.0, ..SyncConfig::default() })?,
            clocks: FrameTimeEstimator::default(), cameras: BTreeMap::new(), options: options.clone(), returned: None, pending_jump: None, exclude_fault_camera: exclude,
            report: Report { disclaimer: DISCLAIMER.into(), scenario: name.into(), seed: description.seed, duration_s: description.duration_s,
                initial_output_warmup_s: if name == "cold-start" { 0.0 } else { 1.1 }, accuracy_start_s: 1.25,
                foot_reference_attachment_m: [0.0, -0.04 * description.skeleton.height_m, -0.03 * description.skeleton.height_m],
                build_profile: if cfg!(debug_assertions) { "debug" } else { "release" }.into(),
                protocol_roundtrip: options.protocol_roundtrip, fixed_transform: options.fixed_transform,
                target_applicability: if description.cameras.len() == 1 { "Monocular: multi-view targets do not apply" } else { "synthetic comparison only; real-world accuracy is not certified" }.into(),
                machine_caveat: "Local CPU wall time including OS scheduling; release/debug and competing processes affect results. No hardware, GPU, camera latency or concurrent VRChat verification.".into(),
                roles: Vec::new(), completion: Vec::new(), camera_diagnostics: Vec::new(), first_multiview_output_s: [None; 3], fusion_step_ms: Distribution::from_samples(&[]), accepted_frames: 0, protocol_rejections: 0, nan_rejections: 0, rate_rejections: 0,
                clock_rejections: 0, stale_epoch_rejections: 0, rejected_views: 0, swapped_frames: 0, max_joint_views: 0, mode_samples: [0; 4], quality_samples: [0; 3], states: Vec::new(), gaps: Vec::new(), camera_jumps: Vec::new(), fault_comparison: None, fusion_issues: Vec::new(),
                limitations: vec!["Registry participation weights are updated without clearing history or changing raw observation scores; fusion also applies its camera join ramp.".into(),
                    "Calibration validation checks finite fixture metadata only; no independent calibration solver is part of this chain.".into(),
                    "Sync exchanges have simulated symmetric 1 ms one-way delay. Initial clocks receive a pre-session warmup; resets/reconnects must converge again for 2 s.".into(),
                    "Accuracy begins at 1.25 s after startup. Still jitter is the worst p95 across true still intervals >=0.5 s; centre is the estimated interval mean. Slide is the maximum diameter over complete truly planted still 10 s windows. Missing/Lost samples break intervals.".into(),
                    "Recovery means first Good non-Predicted output within 80 mm after actual observation return; reconnect requiring revalidation is reported separately. Jump is consecutive output displacement within 1 s of a lifecycle event and includes natural motion.".into()] },
        };
        for camera in &description.cameras {
            engine.registry.register(camera.key, HostTime(0))?;
            engine
                .registry
                .apply(camera.key, Event::PairingStarted, HostTime(0))?;
            engine.registry.apply(
                camera.key,
                Event::Authorized {
                    session: SessionId(1),
                    epoch: CameraEpoch(1),
                },
                HostTime(0),
            )?;
            // Install the pre-calibrated fixture atomically before the first fusion step.
            // No observation is submitted until lifecycle validation and positive weight.
            if !engine
                .fusion
                .set_camera_epoch(camera.key, camera.model, 1.0, CameraEpoch(1))
            {
                return Err(EvalError::Camera);
            }
            let mut state = CameraState::new();
            state.ordinal = engine.report.camera_diagnostics.len();
            engine.report.camera_diagnostics.push(CameraDiagnostics {
                ordinal: state.ordinal,
                ..CameraDiagnostics::default()
            });
            state.model = Some(camera.model);
            state.installed = true;
            engine.cameras.insert(camera.key, state);
        }
        if name == "camera-stall" {
            engine.report.gaps = ROLES
                .iter()
                .map(|role| GapMetrics {
                    role: *role,
                    last_observation_s: None,
                    degraded_after_ms: None,
                    lost_after_ms: None,
                    observation_returned_s: None,
                    recovery_ms: None,
                })
                .collect();
        }
        Ok(engine)
    }

    fn sync_sample(&mut self, exact: ClockMapping, at: HostTime) -> Result<(), EvalError> {
        // Host receive is local; only the three wire timestamps cross encode/decode.
        let t1 = at.add_secs(-0.003);
        let wire = pb::TimeSync {
            round_id: 1,
            device_clock_id: exact.clock.0,
            host_send_ns: t1.0,
            device_receive_ns: exact.to_device(at.add_secs(-0.002)),
            device_send_ns: exact.to_device(at.add_secs(-0.001)),
        };
        let wire = if self.options.protocol_roundtrip {
            let envelope = pb::Envelope {
                protocol_version: 1,
                body: Some(pb::envelope::Body::TimeSync(wire)),
            };
            match mocap_protocol::decode_envelope(&mocap_protocol::encode_envelope(&envelope)?)?
                .body
            {
                Some(pb::envelope::Body::TimeSync(wire)) => wire,
                _ => return Err(ProtocolError::MissingBody.into()),
            }
        } else {
            wire
        };
        let wire = mocap_protocol::validate_time_sync(&wire)?.into_pb();
        self.sync.observe(FourTimestampSample {
            clock: exact.clock,
            t1: HostTime(wire.host_send_ns),
            t2_ns: wire.device_receive_ns,
            t3_ns: wire.device_send_ns,
            t4: at,
        })?;
        Ok(())
    }

    fn restart(
        &mut self,
        key: CameraKey,
        session: SessionId,
        epoch: CameraEpoch,
        now: HostTime,
    ) -> Result<(), EvalError> {
        let state = self
            .registry
            .get(key)
            .ok_or(RegistryError::UnknownCamera)?
            .state();
        let old = self
            .cameras
            .get_mut(&key)
            .ok_or(RegistryError::UnknownCamera)?;
        self.fusion.remove_camera(key);
        old.installed = false;
        old.last_fusion_stats = CameraFusionStats::default();
        if let Some(clock) = old.clock {
            self.sync.reset(clock);
        }
        old.clock = None;
        old.last_sync = None;
        old.time.reset();
        old.sequence.reset();
        old.rate = RateGuard::default();
        if state == State::Disconnected && old.session != session {
            self.registry
                .apply(key, Event::Reconnected { session, epoch }, now)?;
        } else {
            self.registry.apply(key, Event::UserSuspend, now)?;
            self.registry.apply(key, Event::PairingStarted, now)?;
            self.registry
                .apply(key, Event::Authorized { session, epoch }, now)?;
        }
        old.session = session;
        old.epoch = epoch;
        old.model = None;
        Ok(())
    }

    fn packet(
        &mut self,
        packet: ObservationPacket,
        raw: Option<Vec<RawJoint>>,
        description: &ScenarioDescription,
    ) -> Result<(), EvalError> {
        let key = packet.observation.camera;
        let at = packet.observation.received_at;
        let clock = packet.clock_mapping.clock;
        let fault_active = description
            .faults
            .iter()
            .any(|f| f.camera == key && f.active(packet.exposure_time));
        if fault_active {
            let ordinal = self.cameras[&key].ordinal;
            let diag = &mut self.report.camera_diagnostics[ordinal];
            diag.injected_frames += 1;
            diag.altered_timestamp_frames +=
                u64::from(packet.observation.frame_time != packet.exposure_time);
            diag.altered_calibration_frames += u64::from(
                description
                    .cameras
                    .iter()
                    .any(|c| c.key == key && c.model != packet.calibration),
            );
        }
        let needs_restart = {
            let old = self.cameras.get(&key).ok_or(RegistryError::UnknownCamera)?;
            old.session != packet.session
                || old.epoch != packet.observation.epoch
                || old.clock.is_some_and(|c| c != clock)
        };
        if needs_restart {
            self.restart(key, packet.session, packet.observation.epoch, at)?;
            self.pending_jump = Some(("rejoin/revalidation".into(), at.as_secs_f64()));
        }
        let initial = self.cameras[&key].clock.is_none() && at.as_secs_f64() < 0.1;
        if initial {
            for i in 0..12 {
                self.sync_sample(packet.clock_mapping, at.add_secs(-3.6 + i as f64 * 0.3))?;
            }
        }
        if self.cameras[&key]
            .last_sync
            .is_none_or(|last| at.secs_since(last) >= 0.25)
        {
            self.sync_sample(packet.clock_mapping, at)?;
            self.cameras
                .get_mut(&key)
                .ok_or(RegistryError::UnknownCamera)?
                .last_sync = Some(at);
        }
        let old = self
            .cameras
            .get_mut(&key)
            .ok_or(RegistryError::UnknownCamera)?;
        old.clock = Some(clock);
        // Preserve injected timing error. Re-mapping exposure truth itself would erase the fault.
        let injected_ns = packet.observation.frame_time.0 - packet.exposure_time.0;
        let source_time = packet.source_timestamp_ns
            + (injected_ns as f64 / packet.clock_mapping.a).round() as i64;
        let mut wire = wire_frame(&packet, source_time);
        if let Some(raw) = raw {
            wire.joints = raw
                .into_iter()
                .map(|j| pb::JointObservation {
                    joint: j.joint,
                    u: j.u,
                    v: j.v,
                    score: j.score,
                    visibility: j.visibility,
                })
                .collect();
        }
        let checked = (|| -> Result<_, ProtocolError> {
            old.rate.check(at)?;
            let wire = if self.options.protocol_roundtrip {
                let envelope = pb::Envelope {
                    protocol_version: 1,
                    body: Some(pb::envelope::Body::Pose2dFrame(wire)),
                };
                match mocap_protocol::decode_envelope(&mocap_protocol::encode_envelope(&envelope)?)?
                    .body
                {
                    Some(pb::envelope::Body::Pose2dFrame(wire)) => wire,
                    _ => return Err(ProtocolError::MissingBody),
                }
            } else {
                wire
            };
            let checked = mocap_protocol::validate_pose2d_frame(&wire)?;
            old.sequence
                .check(checked.camera_index, checked.camera_epoch, checked.sequence)?;
            old.time.check(checked.frame_timestamp_ns)?;
            Ok(checked)
        })();
        let checked = match checked {
            Ok(checked) => checked,
            Err(error) => {
                self.report.camera_diagnostics[old.ordinal].protocol_fault_rejections +=
                    u64::from(fault_active);
                self.report.protocol_rejections += 1;
                self.report.nan_rejections +=
                    u64::from(matches!(error, ProtocolError::NonFinite(_)));
                self.report.rate_rejections += u64::from(error == ProtocolError::RateLimited);
                self.report.stale_epoch_rejections += u64::from(error == ProtocolError::StaleEpoch);
                return Ok(());
            }
        };
        let state = self
            .registry
            .get(key)
            .ok_or(RegistryError::UnknownCamera)?
            .state();
        if state == State::Authorized {
            self.registry.apply(key, Event::WarmupStarted, at)?;
            self.registry.apply(key, Event::FramesFlowing, at)?;
        }
        let estimate = self.sync.estimate(clock, at);
        if estimate.quality != ClockQuality::Locked {
            self.report.clock_rejections += 1;
            return Ok(());
        }
        let mapping = estimate.mapping.ok_or(SyncError::MissingMapping)?;
        let frame = self.clocks.estimate(
            FrameTimestamp {
                clock,
                timestamp_ns: checked.frame_timestamp_ns,
                kind: checked.timestamp_kind,
                uncertainty_ns: f64::from(checked.timestamp_uncertainty_us) * 1000.0,
            },
            at,
            Some(&mapping),
            None,
        )?;
        let state = self
            .registry
            .get(key)
            .ok_or(RegistryError::UnknownCamera)?
            .state();
        if state == State::TimeSyncing {
            self.registry.apply(key, Event::ClockLocked { clock }, at)?;
            self.registry.apply(
                key,
                Event::CalibrationReady {
                    revision: packet.calibration.intrinsics.revision,
                },
                at,
            )?;
            self.registry.apply(
                key,
                Event::ValidationPassed {
                    evidence: ValidationEvidence {
                        session: packet.session,
                        epoch: packet.observation.epoch,
                        clock,
                        calibration_revision: packet.calibration.intrinsics.revision,
                        network_validated: true,
                        session_validated: true,
                        epoch_validated: true,
                        clock_validated: true,
                        calibration_profile_validated: true,
                    },
                },
                at,
            )?;
            if at.as_secs_f64() >= 1.25 {
                self.pending_jump = Some(("validated-join".into(), at.as_secs_f64()));
            }
        } else if state == State::Degraded {
            self.registry.apply(key, Event::QualityRecovered, at)?;
        }
        let old = self
            .cameras
            .get_mut(&key)
            .ok_or(RegistryError::UnknownCamera)?;
        if old.model != Some(packet.calibration) || !old.installed {
            if !self
                .fusion
                .set_camera_epoch(key, packet.calibration, 1.0, packet.observation.epoch)
            {
                return Err(EvalError::Camera);
            }
            old.model = Some(packet.calibration);
            old.installed = true;
        }
        old.last_frame = Some(frame.time);
        if at.as_secs_f64() >= 3.0
            && self.returned.is_none()
            && self.report.scenario == "camera-stall"
        {
            self.returned = Some(at.as_secs_f64());
        }
        let excluded = self.exclude_fault_camera
            && description
                .faults
                .iter()
                .any(|f| f.camera == key && f.active(packet.exposure_time));
        if excluded {
            return Ok(());
        }
        let mut observation = packet.observation;
        observation.joints = checked.joints;
        observation.frame_time = frame.time;
        observation.frame_time_uncertainty_ns = frame.uncertainty_ns;
        let weight = self.registry.weight(key, at);
        if !self.fusion.set_camera_weight(key, f64::from(weight)) {
            return Err(EvalError::Camera);
        }
        if weight <= 0.0 {
            return Ok(());
        }
        let accepted = self.fusion.push_observation(observation);
        self.report.accepted_frames += u64::from(accepted);
        self.report.camera_diagnostics[old.ordinal].accepted_fault_frames +=
            u64::from(accepted && fault_active);
        Ok(())
    }

    fn camera_diagnostics(&mut self, at: HostTime, description: &ScenarioDescription) {
        for (&key, camera) in &mut self.cameras {
            let Some(current) = self.fusion.camera_stats(key) else {
                continue;
            };
            let diag = &mut self.report.camera_diagnostics[camera.ordinal];
            let settled = description
                .faults
                .iter()
                .any(|f| at.as_secs_f64() >= f.start_s + 0.1 && at.as_secs_f64() < f.end_s);
            macro_rules! accumulate { ($($field:ident),*) => {$(
                let delta = current.$field.saturating_sub(camera.last_fusion_stats.$field);
                diag.total.$field += delta;
                if settled { diag.settled_fault_window.$field += delta; }
            )*}; }
            accumulate!(
                accepted_frames,
                rejected_frames,
                swapped_frames,
                unavailable_estimates,
                score_rejections,
                validation_rejections,
                selected_views,
                consensus_rejections,
                contributed_views
            );
            camera.last_fusion_stats = current;
        }
    }

    fn event(
        &mut self,
        kind: EventKind,
        at: HostTime,
        description: &ScenarioDescription,
    ) -> Result<(), EvalError> {
        match kind {
            EventKind::Observation(packet) => self.packet(*packet, None, description)?,
            EventKind::RawObservation(raw) => {
                self.packet(raw.metadata, Some(raw.joints), description)?
            }
            EventKind::Vr(packet) => {
                self.fusion.push_vr(packet.sample);
            }
            EventKind::Fault(f) => {
                if matches!(f.fault.effect, FaultKind::Disconnect) && f.phase == FaultPhase::Started
                {
                    self.registry.apply(f.fault.camera, Event::Lost, at)?;
                    self.fusion.remove_camera(f.fault.camera);
                    if let Some(old) = self.cameras.get_mut(&f.fault.camera) {
                        old.installed = false;
                    }
                    self.pending_jump = Some(("leave".into(), at.as_secs_f64()));
                }
            }
        }
        Ok(())
    }
}

fn wire_frame(packet: &ObservationPacket, source_time: i64) -> pb::Pose2DFrame {
    let o = &packet.observation;
    pb::Pose2DFrame {
        session_id: packet.session.0,
        camera_index: o.camera.index,
        camera_epoch: o.epoch.0,
        sequence: o.sequence,
        model_id: o.model_id.clone(),
        joint_schema_id: "body-foot-v1".into(),
        model_revision: "synthetic-v1".into(),
        source_clock_id: packet.clock_mapping.clock.0,
        frame_timestamp_ns: source_time,
        timestamp_kind: o.timestamp_kind as i32,
        image_width: o.image_size.width,
        image_height: o.image_size.height,
        orientation: pb::Orientation::Orientation0 as i32,
        crop_to_image: Some(pb::Affine2D {
            a: 1.0,
            d: 1.0,
            ..Default::default()
        }),
        intrinsics_revision: o.intrinsics_revision,
        joints: o
            .joints
            .iter()
            .map(|j| pb::JointObservation {
                joint: j.joint as u32,
                u: j.u,
                v: j.v,
                score: j.score,
                visibility: j.visibility,
            })
            .collect(),
        ..Default::default()
    }
}

struct Measurements {
    positions: [Vec<f64>; 3],
    native_positions: [Vec<f64>; 3],
    rotations: [Vec<f64>; 3],
    poses: [Vec<Option<PoseSample>>; 3],
    missing: [usize; 3],
    steps: Vec<f64>,
    fault_positions: Vec<f64>,
    previous: [Option<Pose3>; 3],
}

impl Measurements {
    fn new() -> Self {
        Self {
            positions: std::array::from_fn(|_| Vec::new()),
            native_positions: std::array::from_fn(|_| Vec::new()),
            rotations: std::array::from_fn(|_| Vec::new()),
            poses: std::array::from_fn(|_| Vec::new()),
            missing: [0; 3],
            steps: Vec::new(),
            fault_positions: Vec::new(),
            previous: [None; 3],
        }
    }
}

/// Evaluate a named scenario without opening any sockets or initializing transport.
pub fn evaluate(name: &str, options: &EvalOptions) -> Result<Report, EvalError> {
    let description = scenario(name)?;
    let (mut report, faulty) = replay(name, &description, options.clone(), false)?;
    if matches!(
        name,
        "bad-calibration" | "unsynchronised" | "mirrored-person" | "lr-swap"
    ) {
        let (_, excluded) = replay(name, &description, options.clone(), true)?;
        let difference = Distribution::from_samples(&faulty)
            .mean
            .zip(Distribution::from_samples(&excluded).mean)
            .map(|(a, b)| a - b);
        if difference.is_some_and(|d| d > 20.0) {
            report.fusion_issues.push(format!("{name}: fault-window mean position error is {:.2} mm worse than excluding the fault camera", difference.unwrap_or_default()));
        }
        report.fault_comparison = Some(FaultComparison {
            fault_window_position_mm: Distribution::from_samples(&faulty),
            excluded_camera_position_mm: Distribution::from_samples(&excluded),
            credited_as_improving_accuracy: false,
        });
    }
    Ok(report)
}

/// Evaluate all CLI fixtures in a fixed order.
pub fn evaluate_suite(options: &EvalOptions) -> Result<SuiteReport, EvalError> {
    Ok(SuiteReport {
        disclaimer: DISCLAIMER.into(),
        reports: SCENARIOS
            .iter()
            .map(|name| evaluate(name, options))
            .collect::<Result<_, _>>()?,
    })
}

fn replay(
    name: &str,
    description: &ScenarioDescription,
    options: EvalOptions,
    exclude: bool,
) -> Result<(Report, Vec<f64>), EvalError> {
    let mut events = description.replay()?.peekable();
    let mut engine = Engine::new(name, description, options, exclude)?;
    let mut output = FusionOutput::default();
    let mut m = Measurements::new();
    let all_roles = [
        TrackerRole::Hip,
        TrackerRole::LeftFoot,
        TrackerRole::RightFoot,
        TrackerRole::Chest,
        TrackerRole::LeftKnee,
        TrackerRole::RightKnee,
        TrackerRole::LeftElbow,
        TrackerRole::RightElbow,
    ];
    let mut completion_errors: [Vec<f64>; 8] = std::array::from_fn(|_| Vec::new());
    let mut completion_modes = [[0; 4]; 8];
    let mut completion_lost = [0; 8];
    let ticks = (description.duration_s * 60.0).round() as usize;
    for tick in 0..=ticks {
        let at = HostTime::from_secs_f64(tick as f64 / 60.0);
        while events.peek().is_some_and(|event| event.at <= at) {
            if let Some(event) = events.next() {
                engine.event(event.kind, event.at, description)?;
            }
        }
        for (&key, camera) in &engine.cameras {
            if camera.last_frame.is_some_and(|t| at.secs_since(t) > 0.1)
                && engine
                    .registry
                    .get(key)
                    .is_some_and(|e| e.state() == State::Active)
            {
                engine.registry.apply(key, Event::QualityDropped, at)?;
            }
        }
        // Start the output loop only after the declared initial lifecycle warmup.
        // Partial startup evidence must not seed persistent monocular depth priors.
        if name != "cold-start" && at.as_secs_f64() < 1.1 {
            continue;
        }
        let start = Instant::now();
        engine.fusion.step_into(at, &mut output);
        let elapsed = start.elapsed().as_secs_f64() * 1000.0;
        engine.camera_diagnostics(at, description);
        for (i, role) in ROLES.iter().enumerate() {
            if engine.report.first_multiview_output_s[i].is_none()
                && output.trackers.iter().any(|p| {
                    p.role == *role
                        && p.quality != TrackingQuality::Lost
                        && p.mode == TrackingMode::MultiView
                })
            {
                engine.report.first_multiview_output_s[i] = Some(at.as_secs_f64());
            }
        }
        if at.as_secs_f64() < engine.report.accuracy_start_s {
            continue;
        }
        m.steps.push(elapsed);
        let max_views = output.joints.iter().map(|j| j.views).max().unwrap_or(0);
        engine.report.max_joint_views = engine.report.max_joint_views.max(max_views);
        let c = engine.registry.counts(at);
        if tick % 15 == 0 || engine.pending_jump.is_some() {
            engine.report.states.push(StateSample {
                time_s: at.as_secs_f64(),
                counts: StateCounts {
                    registered: c.registered,
                    connected: c.connected,
                    contributing: c.contributing,
                },
                max_joint_views: max_views,
            });
        }
        let truth = description
            .motion
            .sample(&description.skeleton, at.as_secs_f64());
        let mut jump: Option<f64> = None;
        for (i, role) in all_roles.iter().enumerate() {
            let tracker = output
                .trackers
                .iter()
                .find(|t| t.role == *role)
                .filter(|t| t.quality != TrackingQuality::Lost);
            if let Some(t) = tracker {
                let reference = match role {
                    TrackerRole::Hip => truth.trackers[0].pose.position,
                    TrackerRole::LeftFoot | TrackerRole::RightFoot => {
                        let side = if *role == TrackerRole::LeftFoot { 1 } else { 2 };
                        truth.trackers[side].pose.position
                            + truth.trackers[side].pose.rotation
                                * (mocap_core::Vec3::new(0.0, -0.04, -0.03)
                                    * description.skeleton.height_m)
                    }
                    TrackerRole::Chest => {
                        (truth.joints[Joint::LeftShoulder.index()]
                            + truth.joints[Joint::RightShoulder.index()])
                            * 0.5
                    }
                    TrackerRole::LeftKnee => truth.joints[Joint::LeftKnee.index()],
                    TrackerRole::RightKnee => truth.joints[Joint::RightKnee.index()],
                    TrackerRole::LeftElbow => truth.joints[Joint::LeftElbow.index()],
                    TrackerRole::RightElbow => truth.joints[Joint::RightElbow.index()],
                };
                let (position, rotation) = coords::to_unity(t.pose);
                let pose = coords::from_unity(position, rotation);
                let transform = engine.options.fixed_transform;
                let position = transform.rotation * pose.position + transform.position;
                completion_errors[i].push((position - reference).norm() * 1000.0);
                completion_modes[i][match t.mode {
                    TrackingMode::MultiView => 0,
                    TrackingMode::Monocular => 1,
                    TrackingMode::Predicted => 2,
                    TrackingMode::Inferred => 3,
                }] += 1;
            } else {
                completion_lost[i] += 1;
            }
        }
        for (i, role) in ROLES.iter().enumerate() {
            // A fixed, fixture-defined local tracker attachment, not a fitted alignment.
            // Fusion's foot origin is halfway between heel and the three-toe mean.
            let reference_position = if i == 0 {
                truth.trackers[i].pose.position
            } else {
                truth.trackers[i].pose.position
                    + truth.trackers[i].pose.rotation
                        * (mocap_core::Vec3::new(0.0, -0.04, -0.03) * description.skeleton.height_m)
            };
            let tracker = output.trackers.iter().find(|p| p.role == *role);
            let quality = tracker.map_or(TrackingQuality::Lost, |p| p.quality);
            engine.report.quality_samples[match quality {
                TrackingQuality::Good => 0,
                TrackingQuality::Degraded => 1,
                TrackingQuality::Lost => 2,
            }] += 1;
            let obs_time = if i == 0 {
                output.joints[Joint::LeftHip.index()]
                    .observation_time
                    .zip(output.joints[Joint::RightHip.index()].observation_time)
                    .map(|(a, b)| a.min(b))
            } else {
                output.joints[if i == 1 {
                    Joint::LeftAnkle
                } else {
                    Joint::RightAnkle
                }
                .index()]
                .observation_time
            };
            let transform = engine.options.fixed_transform;
            let mut error = None;
            if let Some(p) = tracker.filter(|p| p.quality != TrackingQuality::Lost) {
                let (position, rotation) = coords::to_unity(p.pose);
                let mut pose = coords::from_unity(position, rotation);
                pose.position = transform.rotation * pose.position + transform.position;
                pose.rotation = transform.rotation * pose.rotation;
                let e = (pose.position - reference_position).norm() * 1000.0;
                #[cfg(test)]
                if std::env::var_os("MOCAP_SETTLE_TRACE").is_some()
                    && ((name == "walking-4" && i == 1 && (2.4..2.65).contains(&at.as_secs_f64()))
                        || (name == "monocular" && i == 0 && at.as_secs_f64() < 1.3))
                {
                    println!(
                        "{name} settle {:.4}: error {:.3} mm; signed height error {:.3} mm; signed depth error {:.3} mm; contact {}",
                        at.as_secs_f64(),
                        e,
                        (pose.position.y - reference_position.y) * 1000.0,
                        (pose.position.z - reference_position.z) * 1000.0,
                        output.stats.contacts[0]
                    );
                }
                m.native_positions[i]
                    .push((pose.position - truth.trackers[i].pose.position).norm() * 1000.0);
                if !e.is_finite() {
                    engine
                        .report
                        .fusion_issues
                        .push("non-finite fusion output".into());
                }
                m.positions[i].push(e);
                error = Some(e);
                m.rotations[i].push(
                    pose.rotation
                        .angle_to(&truth.trackers[i].pose.rotation)
                        .to_degrees(),
                );
                m.poses[i].push(Some(PoseSample {
                    at: at.as_secs_f64(),
                    estimated: pose.position,
                    truth: reference_position,
                    planted: i > 0 && truth.contact[i - 1],
                }));
                if let Some(previous) = m.previous[i] {
                    let d = (previous.position - pose.position).norm() * 1000.0;
                    jump = Some(jump.map_or(d, |old| old.max(d)));
                }
                m.previous[i] = Some(pose);
                engine.report.mode_samples[match p.mode {
                    TrackingMode::MultiView => 0,
                    TrackingMode::Monocular => 1,
                    TrackingMode::Predicted => 2,
                    TrackingMode::Inferred => 3,
                }] += 1;
                if (2.0..3.0).contains(&at.as_secs_f64()) {
                    m.fault_positions.push(e);
                }
            } else {
                m.missing[i] += 1;
                m.poses[i].push(None);
                m.previous[i] = None;
            }
            if let Some(gap) = engine.report.gaps.get_mut(i) {
                if at.as_secs_f64() < 2.0 {
                    gap.last_observation_s = obs_time.map(HostTime::as_secs_f64);
                } else if at.as_secs_f64() < 3.0 {
                    if let Some(last) = obs_time.map(HostTime::as_secs_f64) {
                        gap.last_observation_s =
                            Some(gap.last_observation_s.map_or(last, |old| old.max(last)));
                    }
                    if gap.degraded_after_ms.is_none() && quality == TrackingQuality::Degraded {
                        gap.degraded_after_ms = gap
                            .last_observation_s
                            .map(|last| (at.as_secs_f64() - last) * 1000.0);
                    }
                    if gap.lost_after_ms.is_none() && quality == TrackingQuality::Lost {
                        gap.lost_after_ms = gap
                            .last_observation_s
                            .map(|last| (at.as_secs_f64() - last) * 1000.0);
                    }
                } else if let Some(returned) = engine.returned {
                    gap.observation_returned_s = Some(returned);
                    if gap.recovery_ms.is_none()
                        && quality == TrackingQuality::Good
                        && tracker.is_some_and(|p| p.mode != TrackingMode::Predicted)
                        && error.is_some_and(|e| e <= 80.0)
                    {
                        gap.recovery_ms = Some((at.as_secs_f64() - returned) * 1000.0);
                    }
                }
            }
        }
        if let Some((event, when)) = engine.pending_jump.take() {
            engine.report.camera_jumps.push(CameraJump {
                event,
                at_s: when,
                max_jump_mm: jump,
                observed_window_s: (at.as_secs_f64() - when).clamp(0.0, 1.0),
            });
        }
        if let Some(last) = engine.report.camera_jumps.last_mut()
            && at.as_secs_f64() - last.at_s <= 1.0
            && let Some(jump) = jump
        {
            last.max_jump_mm = Some(last.max_jump_mm.map_or(jump, |old| old.max(jump)));
            last.observed_window_s = (at.as_secs_f64() - last.at_s).clamp(0.0, 1.0);
        }
        engine.report.rejected_views = output.stats.rejected_views;
        engine.report.swapped_frames = output.stats.swapped_frames;
    }
    engine.report.completion = all_roles
        .iter()
        .enumerate()
        .map(|(i, role)| CompletionMetrics {
            role: *role,
            position_error_mm: Distribution::from_samples(&completion_errors[i]),
            modes: completion_modes[i],
            lost: completion_lost[i],
        })
        .collect();
    engine.report.roles = ROLES
        .iter()
        .enumerate()
        .map(|(i, role)| {
            let (jitter, slide) = stability(&m.poses[i]);
            RoleMetrics {
                role: *role,
                position_error_mm: Distribution::from_samples(&m.positions[i]),
                native_synthetic_tracker_error_mm: Distribution::from_samples(
                    &m.native_positions[i],
                ),
                rotation_error_deg: Distribution::from_samples(&m.rotations[i]),
                still_jitter_p95_mm: if i > 0 { jitter } else { None },
                planted_slide_10s_mm: if i > 0 { slide } else { None },
                evaluated_samples: m.positions[i].len(),
                missing_or_lost_samples: m.missing[i],
            }
        })
        .collect();
    engine.report.fusion_step_ms = Distribution::from_samples(&m.steps);
    for role in &engine.report.roles {
        if description.cameras.len() > 1 {
            if let Some(jitter) = role.still_jitter_p95_mm.filter(|v| *v > 10.0) {
                engine.report.fusion_issues.push(format!("{name} {:?}: true-still jitter p95 {jitter:.2} mm exceeds the 10 mm synthetic comparison target (includes settling after motion)", role.role));
            }
            if let Some(slide) = role.planted_slide_10s_mm.filter(|v| *v > 20.0) {
                engine.report.fusion_issues.push(format!("{name} {:?}: true-planted 10 s slide {slide:.2} mm exceeds the 20 mm synthetic comparison target", role.role));
            }
        }
        if role.position_error_mm.p95.is_some_and(|p| p > 80.0) && description.cameras.len() > 1 {
            engine.report.fusion_issues.push(format!("{name} {:?}: fixed-frame synthetic position p95 {:.2} mm exceeds the 80 mm comparison target", role.role, role.position_error_mm.p95.unwrap_or_default()));
        }
        if role.rotation_error_deg.p95.is_some_and(|p| p > 20.0) && description.cameras.len() > 1 {
            engine.report.fusion_issues.push(format!("{name} {:?}: fixed-axis synthetic rotation p95 {:.2} deg exceeds the 20 deg comparison target", role.role, role.rotation_error_deg.p95.unwrap_or_default()));
        }
        if name == "cold-start" && role.missing_or_lost_samples > 0 {
            engine.report.fusion_issues.push(format!("cold-start {:?}: {}/{} evaluated outputs are missing/Lost despite four live calibrated views; early partial-weight monocular initialization fails to recover", role.role, role.missing_or_lost_samples, role.missing_or_lost_samples + role.evaluated_samples));
        }
    }
    for gap in &engine.report.gaps {
        let config = &engine.options.fusion_config;
        let degraded_ms = config.degraded_after_s.min(config.buffer.nearest_limit_s) * 1000.0;
        let lost_ms = config.completion_hold_s * 1000.0;
        if gap.degraded_after_ms.is_none_or(|d| {
            !(degraded_ms - 0.001..=degraded_ms + 1000.0 / 60.0 + 0.001).contains(&d)
        }) || gap
            .lost_after_ms
            .is_none_or(|d| !(lost_ms - 0.001..=lost_ms + 1000.0 / 60.0 + 0.001).contains(&d))
        {
            engine.report.fusion_issues.push(format!("camera-stall {:?}: transition differs from configured hold quality/expiry ({degraded_ms}/{lost_ms} ms) plus one output tick; Degraded={:?}, Lost={:?}", gap.role, gap.degraded_after_ms, gap.lost_after_ms));
        }
    }
    if engine.report.max_joint_views > 4 {
        engine
            .report
            .fusion_issues
            .push("per-joint view limit exceeded four".into());
    }
    Ok((engine.report, m.fault_positions))
}

#[cfg(test)]
mod diagnostics {
    use super::*;

    #[test]
    #[ignore = "release-only causal settling and noise ablation"]
    fn settling_ablation() {
        for name in ["walking-2", "walking-4", "standing-4", "monocular"] {
            for policy in [
                "default",
                "no-noise",
                "no-contact",
                "no-prediction",
                "no-smoothing",
                "no-noise-no-smoothing",
                "no-vr",
                "distant-floor",
            ] {
                let mut description = scenario(name).expect("fixture");
                let mut options = EvalOptions::default();
                if policy.contains("no-noise") {
                    for camera in &mut description.cameras {
                        camera.stream.pixel_noise_std = 0.0;
                    }
                }
                if policy == "no-vr" {
                    description.vr = None;
                }
                match policy {
                    "no-contact" => options.fusion_config.contact.enter_duration_s = 100.0,
                    "no-prediction" => options.fusion_config.prediction_limit_s = 1e-9,
                    "distant-floor" => options.fusion_config.floor_y = -10.0,
                    "no-smoothing" | "no-noise-no-smoothing" => {
                        options.fusion_config.filter_min_cutoff_hz = 1000.0
                    }
                    _ => {}
                }
                let (report, _) = replay(name, &description, options, false).expect("replay");
                println!(
                    "{name} {policy}: pos {:?}; jitter {:?}; rotation {:?}",
                    report
                        .roles
                        .iter()
                        .map(|r| r.position_error_mm.p95)
                        .collect::<Vec<_>>(),
                    report
                        .roles
                        .iter()
                        .map(|r| r.still_jitter_p95_mm)
                        .collect::<Vec<_>>(),
                    report
                        .roles
                        .iter()
                        .map(|r| r.rotation_error_deg.p95)
                        .collect::<Vec<_>>()
                );
            }
        }
    }
}
