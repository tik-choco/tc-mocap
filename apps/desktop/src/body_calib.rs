//! Bounded body detections, solved away from capture and OSC.
use super::calib;
use super::vr_calib::Binding;
use crate::{Config, Error, Result};
use mocap_body_fusion::{BodyFusion, FusionConfig};
use mocap_calibration::{
    body_anchored::{
        BodyAnchoredCalibration, BodyAnchoredConfig, BodyAnchoredError, BodyAnchoredProgress,
        BodyAnchoredReport, FusedCameraRegistration, RegistrationJoint,
    },
    profile::{BodyAnchoredMetadata, CalibrationProfile},
};
use mocap_core::*;
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, VecDeque},
    sync::{
        Arc, RwLock,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::Duration,
};
use tokio::sync::oneshot;

// Bounded queue for four camera streams; ingestion never waits on solving.
// Four seconds of headroom also leaves room for Finish after a two-second burst.
const COLLECTION_QUEUE_CAPACITY: usize = 2048;
const PROGRESS_INTERVAL: Duration = Duration::from_millis(250);

enum Command {
    Observation(Pose2DObservation),
    Finish,
    Accept(oneshot::Sender<Result<Vec<CalibrationProfile>>>),
}
#[derive(Clone)]
pub(crate) struct Session {
    pub generation: u64,
    pub bindings: Arc<BTreeMap<CameraKey, Binding>>,
    pub snapshot: Arc<RwLock<Value>>,
    tx: mpsc::SyncSender<Command>,
    collecting: Arc<AtomicBool>,
    failed: Arc<AtomicBool>,
    canceled: Arc<AtomicBool>,
    pending_review: Arc<AtomicBool>,
    started: std::time::Instant,
    height_m: f64,
    pub addition: Option<Arc<Addition>>,
}

/// Immutable reference world and bindings; target observations never enter reference fusion.
pub(crate) struct Addition {
    pub target: CameraKey,
    pub profiles: BTreeMap<CameraKey, CalibrationProfile>,
    pub metadata: BodyAnchoredMetadata,
}

enum Solver {
    Full(BodyAnchoredCalibration),
    Add(Box<RegistrationCollector>),
}

struct RegistrationCollector {
    solver: FusedCameraRegistration,
    fusion: BodyFusion,
    addition: Arc<Addition>,
    latest: BTreeMap<CameraKey, HostTime>,
    pending: VecDeque<Pose2DObservation>,
}

impl Solver {
    fn push(&mut self, mut o: Pose2DObservation) -> std::result::Result<(), BodyAnchoredError> {
        match self {
            Self::Full(s) => {
                let points: Vec<_> = o
                    .joints
                    .iter()
                    .map(|j| (j.joint, f64::from(j.u), f64::from(j.v), j.score))
                    .collect();
                s.push_keypoints(o.camera, o.frame_time, &points)
            }
            Self::Add(s) => {
                if o.camera == s.addition.target {
                    let mut seen = [false; JOINT_COUNT];
                    for j in &o.joints {
                        if seen[j.joint.index()]
                            || !j.score.is_finite()
                            || !(0.0..=1.0).contains(&j.score)
                            || !j.u.is_finite()
                            || !j.v.is_finite()
                            || j.u < 0.0
                            || j.v < 0.0
                            || j.u >= o.image_size.width as f32
                            || j.v >= o.image_size.height as f32
                        {
                            return Err(BodyAnchoredError::InvalidSample);
                        }
                        seen[j.joint.index()] = true;
                    }
                    if s.pending
                        .back()
                        .is_some_and(|last| last.frame_time >= o.frame_time)
                    {
                        return Err(BodyAnchoredError::NonMonotonicTime);
                    }
                    if s.pending.len() >= 128 {
                        return Err(BodyAnchoredError::InvalidSample);
                    }
                    s.pending.push_back(o);
                } else if let Some(p) = s.addition.profiles.get(&o.camera) {
                    let lag = p.body_anchored.as_ref().map_or(0.0, |m| m.lag_s);
                    o.frame_time = o.frame_time.add_secs(-lag);
                    if s.latest
                        .get(&o.camera)
                        .is_some_and(|last| *last >= o.frame_time)
                    {
                        return Err(BodyAnchoredError::NonMonotonicTime);
                    }
                    s.latest.insert(o.camera, o.frame_time);
                    o.intrinsics_revision = p.intrinsics.revision;
                    if !s.fusion.push_observation(o) {
                        return Err(BodyAnchoredError::InvalidSample);
                    }
                }
                s.drain()
            }
        }
    }
    fn progress(&self) -> Vec<BodyAnchoredProgress> {
        match self {
            Self::Full(s) => s.progress(),
            Self::Add(s) => vec![s.solver.progress()],
        }
    }
    fn solve(&self) -> std::result::Result<BodyAnchoredReport, BodyAnchoredError> {
        match self {
            Self::Full(s) => s.solve(),
            Self::Add(s) => {
                let r = s.solver.solve();
                Ok(BodyAnchoredReport {
                    cameras: r.camera.into_iter().collect(),
                    leave_one_out: vec![],
                    cross_camera: None,
                    world: Some(s.addition.metadata.world.clone()),
                    world_evidence: None,
                    optimization: None,
                    confidence: if r.monocular_reference || s.addition.metadata.monocular {
                        mocap_calibration::vr_anchored::CalibrationConfidence::SingleCameraUnverified
                    } else {
                        s.addition.metadata.confidence
                    },
                    method: "body_floor_registration_v1".into(),
                    world_kind: "body_floor".into(),
                    failed_gates: r.failed_gates,
                    passed: r.passed,
                    monocular: r.monocular_reference || s.addition.metadata.monocular,
                    assumed_fov: false,
                    bone_length_relative_mad: None,
                })
            }
        }
    }
}

impl RegistrationCollector {
    fn drain(&mut self) -> std::result::Result<(), BodyAnchoredError> {
        if self.latest.len() != self.addition.profiles.len() {
            return Ok(());
        }
        let Some(latest) = self.latest.values().min().copied() else {
            return Ok(());
        };
        while self.pending.front().is_some_and(|o| o.frame_time <= latest) {
            let Some(o) = self.pending.pop_front() else {
                break;
            };
            // A long source gap is missing evidence, never a held/predicted reference.
            if latest.secs_since(o.frame_time) > 0.15 {
                continue;
            }
            let output = self.fusion.step(o.frame_time);
            let joints: Vec<_> = o
                .joints
                .iter()
                .filter_map(|j| {
                    let fused = &output.joints[j.joint.index()];
                    let fresh = fused
                        .observation_time
                        .is_some_and(|t| o.frame_time.secs_since(t).abs() <= 0.04);
                    if j.score < 0.5
                        || fused.quality == TrackingQuality::Lost
                        || !fresh
                        || (fused.mode == TrackingMode::Monocular
                            && self.addition.profiles.len() != 1)
                        || !matches!(
                            fused.mode,
                            TrackingMode::MultiView | TrackingMode::Monocular
                        )
                    {
                        return None;
                    }
                    Some(RegistrationJoint {
                        joint: j.joint,
                        world: Point3::from(fused.position?),
                        u: f64::from(j.u),
                        v: f64::from(j.v),
                        monocular: fused.mode == TrackingMode::Monocular,
                    })
                })
                .collect();
            self.solver.push(o.frame_time, &joints)?;
        }
        Ok(())
    }
}
impl Session {
    pub fn start(
        config: Config,
        height_m: f64,
        generation: u64,
        bindings: BTreeMap<CameraKey, Binding>,
        stop: Arc<AtomicBool>,
    ) -> Result<Self> {
        Self::start_with_addition(config, height_m, generation, bindings, stop, None)
    }
    pub fn start_with_addition(
        _config: Config,
        height_m: f64,
        generation: u64,
        bindings: BTreeMap<CameraKey, Binding>,
        stop: Arc<AtomicBool>,
        addition: Option<Addition>,
    ) -> Result<Self> {
        if bindings.is_empty() || bindings.len() > 4 {
            return Err(Error::Invalid("1〜4台のカメラが必要です"));
        }
        validate_height(height_m)?;
        let mut full = BodyAnchoredCalibration::new(BodyAnchoredConfig::default(), Some(height_m))
            .map_err(|_| Error::Invalid("身体校正の設定が不正です"))?;
        for (key, b) in &bindings {
            let size = b.configuration.resolution;
            full.add_camera(*key, size.width, size.height, b.known)
                .map_err(|_| Error::Invalid("カメラ設定を確認してください"))?;
        }
        let addition = addition.map(Arc::new);
        let mut solver = if let Some(a) = &addition {
            let b = bindings
                .get(&a.target)
                .ok_or(Error::Invalid("追加カメラがありません"))?;
            let size = b.configuration.resolution;
            let solver = FusedCameraRegistration::new(
                a.target,
                size.width,
                size.height,
                b.known,
                a.profiles.len(),
            )
            .map_err(|_| Error::Invalid("追加カメラの設定が不正です"))?;
            let mut fusion = BodyFusion::new(FusionConfig::default());
            for (key, p) in &a.profiles {
                let b = bindings
                    .get(key)
                    .ok_or(Error::Invalid("参照カメラがありません"))?;
                if !fusion.set_camera_epoch(
                    *key,
                    CameraModel {
                        intrinsics: p.intrinsics,
                        extrinsics: p.extrinsics,
                    },
                    1.0,
                    b.epoch,
                ) {
                    return Err(Error::Invalid("参照カメラの設定が不正です"));
                }
            }
            Solver::Add(Box::new(RegistrationCollector {
                solver,
                fusion,
                addition: a.clone(),
                latest: BTreeMap::new(),
                pending: VecDeque::new(),
            }))
        } else {
            Solver::Full(full)
        };
        let (tx, rx) = mpsc::sync_channel(COLLECTION_QUEUE_CAPACITY);
        let s = Self {
            generation,
            height_m,
            addition,
            started: std::time::Instant::now(),
            bindings: Arc::new(bindings),
            snapshot: Arc::new(RwLock::new(
                json!({"phase":"collecting","error":null,"progress":[],"result":null}),
            )),
            tx,
            collecting: Arc::new(AtomicBool::new(true)),
            failed: Arc::new(AtomicBool::new(false)),
            canceled: Arc::new(AtomicBool::new(false)),
            pending_review: Arc::new(AtomicBool::new(true)),
        };
        let worker = s.clone();
        std::thread::Builder::new()
            .name("body-calibration".into())
            .spawn(move || {
                let mut report: Option<BodyAnchoredReport> = None;
                let mut models = BTreeMap::new();
                let started = std::time::Instant::now();
                let mut last_progress = std::time::Instant::now();
                let mut pending = None;
                while !worker.canceled.load(Ordering::Acquire) && !stop.load(Ordering::Acquire) {
                    if worker.failed.load(Ordering::Acquire) && worker.status()["phase"] != "failed"
                    {
                        worker.fail("collection_queue_capacity");
                    }
                    // A full collection is enough data: solve it instead of failing.
                    if worker.collecting.load(Ordering::Acquire)
                        && started.elapsed() > Duration::from_secs(120)
                    {
                        worker.collecting.store(false, Ordering::Release);
                        pending = Some(Command::Finish);
                    }
                    let command = match pending
                        .take()
                        .map_or_else(|| rx.recv_timeout(Duration::from_millis(50)), Ok)
                    {
                        Ok(c) => c,
                        Err(mpsc::RecvTimeoutError::Timeout) => {
                            if worker.collecting.load(Ordering::Acquire)
                                && last_progress.elapsed() >= PROGRESS_INTERVAL
                            {
                                worker.progress(&solver);
                                last_progress = std::time::Instant::now();
                            }
                            continue;
                        }
                        Err(_) => break,
                    };
                    let result = match command {
                        Command::Observation(o)
                            if report.is_none() && !worker.failed.load(Ordering::Acquire) =>
                        {
                            if models.get(&o.camera).is_some_and(|m| m != &o.model_id) {
                                worker.fail("detection_model_changed");
                                continue;
                            }
                            models.insert(o.camera, o.model_id.clone());
                            solver.push(o)
                        }
                        Command::Finish => {
                            if report.is_some() || worker.failed.load(Ordering::Acquire) {
                                continue;
                            }
                            worker.set_phase("solving");
                            worker.progress(&solver);
                            match solver.solve() {
                                Ok(r) => {
                                    if worker.canceled.load(Ordering::Acquire)
                                        || stop.load(Ordering::Acquire)
                                    {
                                        break;
                                    }
                                    if let Ok(mut value) = worker.snapshot.write() {
                                        value["result"] = summary(&r);
                                        value["phase"] =
                                            json!(if r.passed { "done" } else { "failed" });
                                    }
                                    if !r.passed {
                                        worker.pending_review.store(false, Ordering::Release);
                                    }
                                    report = Some(r);
                                }
                                Err(_) => worker.fail("solver_failed"),
                            }
                            continue;
                        }
                        Command::Accept(reply) => {
                            let result = (|| {
                                if worker.failed.load(Ordering::Acquire)
                                    || worker.canceled.load(Ordering::Acquire)
                                {
                                    return Err(Error::Invalid("身体校正をやり直してください"));
                                }
                                let r = report.as_ref().filter(|r| r.passed).ok_or(
                                    Error::Invalid("品質条件を満たす校正結果がありません"),
                                )?;
                                let date = calib::utc_date()?;
                                let space_id = if let Some(a) = &worker.addition { a.metadata.space_id.clone() } else { format!(
                                    "{}-{}-{}",
                                    date,
                                    generation,
                                    std::time::SystemTime::now()
                                        .duration_since(std::time::UNIX_EPOCH)
                                        .map_err(|_| Error::Invalid("システム時計が不正です"))?
                                        .as_nanos()
                                ) };
                                let profiles: Vec<_> = r
                                    .cameras
                                    .iter()
                                    .map(|c| {
                                        CalibrationProfile::from_body_anchored(
                                            worker.bindings[&c.camera].configuration.clone(),
                                            c,
                                            r,
                                            worker.height_m,
                                            &date,
                                            &space_id,
                                        )
                                    })
                                    .collect::<std::result::Result<_, mocap_calibration::CalibrationError>>()
                                    .map_err(|_| {
                                        Error::Invalid("身体校正結果の保存形式が不正です")
                                    })?;
                                Ok(profiles)
                            })();
                            let _ = reply.send(result);
                            continue;
                        }
                        _ => continue,
                    };
                    if let Err(error) = result {
                        use mocap_calibration::body_anchored::BodyAnchoredError;
                        if matches!(error, BodyAnchoredError::Capacity) {
                            worker.collecting.store(false, Ordering::Release);
                            pending = Some(Command::Finish);
                            continue;
                        }
                        worker.failed.store(true, Ordering::Release);
                        worker.fail(match error {
                            BodyAnchoredError::Capacity => "collection_capacity",
                            BodyAnchoredError::NonMonotonicTime => "capture_time_changed",
                            _ => "invalid_detection",
                        });
                    }
                    if worker.collecting.load(Ordering::Acquire)
                        && last_progress.elapsed() >= PROGRESS_INTERVAL
                    {
                        // Ingest the backlog before doing collection advice.
                        // Keep the command we peeked: no observations are dropped.
                        match rx.try_recv() {
                            Ok(command) => pending = Some(command),
                            Err(mpsc::TryRecvError::Empty) => {
                                worker.progress(&solver);
                                last_progress = std::time::Instant::now();
                            }
                            Err(mpsc::TryRecvError::Disconnected) => break,
                        }
                    }
                }
            })?;
        Ok(s)
    }
    fn progress(&self, solver: &Solver) {
        let progress: Vec<_> = solver
            .progress()
            .into_iter()
            .map(|p| {
                let key = format!("{}:{}", p.camera.device.0, p.camera.index);
                let mut v = serde_json::to_value(p).unwrap_or(Value::Null);
                v["key"] = json!(key);
                v["label"] = json!(format!("Camera {}", v["camera"]["index"]));
                v
            })
            .collect();
        if let Ok(mut v) = self.snapshot.write() {
            v["progress"] = json!(progress);
        }
    }
    pub fn observation(&self, o: &Pose2DObservation) {
        self.feed(Command::Observation(o.clone()));
    }
    fn feed(&self, c: Command) {
        if self.collecting.load(Ordering::Acquire)
            && !self.canceled.load(Ordering::Acquire)
            && self.tx.try_send(c).is_err()
        {
            self.failed.store(true, Ordering::Release);
            self.collecting.store(false, Ordering::Release);
        }
    }
    pub fn finish(&self) -> Result<()> {
        if self.canceled.load(Ordering::Acquire)
            || self.failed.load(Ordering::Acquire)
            || !self.collecting.swap(false, Ordering::AcqRel)
        {
            return Err(Error::Invalid("身体校正の収集を開始してください"));
        }
        self.tx.try_send(Command::Finish).map_err(|_| {
            self.fail("collection_queue_capacity");
            Error::Busy
        })
    }
    pub async fn accept(&self) -> Result<Vec<CalibrationProfile>> {
        let (tx, rx) = oneshot::channel();
        self.tx
            .try_send(Command::Accept(tx))
            .map_err(|_| Error::Busy)?;
        rx.await.map_err(|_| Error::Stopped)?
    }
    pub fn cancel(&self) {
        self.pending_review.store(false, Ordering::Release);
        self.canceled.store(true, Ordering::Release);
        self.collecting.store(false, Ordering::Release);
        self.failed.store(false, Ordering::Release);
        self.set_phase("cancelled");
    }
    pub fn abort(&self, error: &str) {
        self.fail(error);
        self.canceled.store(true, Ordering::Release);
    }
    pub fn is_canceled(&self) -> bool {
        self.canceled.load(Ordering::Acquire)
    }
    pub fn is_pending(&self) -> bool {
        self.pending_review.load(Ordering::Acquire)
    }
    pub fn set_phase(&self, phase: &str) {
        if phase == "accepted" {
            self.pending_review.store(false, Ordering::Release);
        }
        if let Ok(mut v) = self.snapshot.write() {
            v["phase"] = json!(phase);
        }
    }
    pub fn fail(&self, error: &str) {
        if self.canceled.load(Ordering::Acquire) {
            return;
        }
        self.pending_review.store(false, Ordering::Release);
        self.failed.store(true, Ordering::Release);
        self.collecting.store(false, Ordering::Release);
        if let Ok(mut v) = self.snapshot.write() {
            v["phase"] = json!("failed");
            v["error"] = json!(error);
        }
    }
    pub fn status(&self) -> Value {
        let mut value = self
            .snapshot
            .try_read()
            .map(|v| v.clone())
            .unwrap_or(json!({"phase":"busy"}));
        if self.failed.load(Ordering::Acquire) && value["phase"] != "failed" {
            value["phase"] = json!("failed");
            value["error"] = json!("collection_queue_capacity");
        }
        value["elapsed_s"] = json!(self.started.elapsed().as_secs_f64());
        value["height_m"] = json!(self.height_m);
        value["mode"] = json!(if self.addition.is_some() {
            "add_camera"
        } else {
            "full"
        });
        value["phase_hint"] = json!(if self.started.elapsed().as_secs_f64() < 3.0 {
            "3秒まっすぐ立つ"
        } else if self
            .addition
            .as_ref()
            .is_some_and(|a| a.profiles.len() == 1)
        {
            "前後に動かず、まっすぐ立ったまま左右にゆっくり移動する"
        } else if self.addition.is_none() && self.bindings.len() == 1 {
            "姿勢をまっすぐ保ち、左右に移動して腕を回す"
        } else {
            "歩いて腕を回す"
        });
        value
    }
}

pub(crate) fn validate_height(height_m: f64) -> Result<()> {
    if !height_m.is_finite() || !(0.9..=2.3).contains(&height_m) {
        return Err(Error::Invalid("身長は90〜230 cmの範囲で入力してください"));
    }
    Ok(())
}

impl super::Engine {
    pub(super) fn start_body(
        &mut self,
        height: Option<f64>,
        target: Option<CameraKey>,
    ) -> Result<()> {
        use mocap_calibration::profile::CalibrationWorld;
        use mocap_camera_registry::State;
        if self.vr_session.as_ref().is_some_and(|s| {
            matches!(
                s.status()["phase"].as_str(),
                Some("collecting" | "solving" | "review")
            )
        }) || self
            .body_session
            .as_ref()
            .is_some_and(|s| matches!(s.status()["phase"].as_str(), Some("collecting" | "solving")))
            || !self.sessions.is_empty()
        {
            return Err(Error::Busy);
        }
        let addition = if let Some(target) = target {
            if self.installed.contains(&target)
                || self.installed.is_empty()
                || self.installed.len() >= 4
            {
                return Err(Error::Invalid(
                    "校正済みカメラとは別のカメラを1台選んでください",
                ));
            }
            let profiles: BTreeMap<_, _> = self
                .installed
                .iter()
                .map(|key| {
                    let p = self
                        .profiles
                        .get(key)
                        .filter(|p| p.world == CalibrationWorld::BodyFloor)
                        .ok_or(Error::Invalid("身体基準の校正済みカメラが必要です"))?;
                    Ok((*key, p.clone()))
                })
                .collect::<Result<_>>()?;
            let mut metadata = profiles
                .values()
                .next()
                .and_then(|p| p.body_anchored.clone())
                .ok_or(Error::Invalid("身体基準の校正済みカメラが必要です"))?;
            if profiles.values().any(|p| {
                p.body_anchored.as_ref().is_none_or(|m| {
                    m.space_id != metadata.space_id || m.height_m != metadata.height_m
                })
            }) {
                return Err(Error::Invalid("校正の世界または身長が一致しません"));
            }
            if profiles
                .values()
                .any(|p| p.body_anchored.as_ref().is_some_and(|m| m.monocular))
            {
                metadata.monocular = true;
                metadata.confidence =
                    mocap_calibration::vr_anchored::CalibrationConfidence::SingleCameraUnverified;
            }
            Some(Addition {
                target,
                profiles,
                metadata,
            })
        } else {
            None
        };
        let height_m = addition
            .as_ref()
            .map(|a| a.metadata.height_m)
            .or(height)
            .ok_or(Error::Invalid("身長を入力してください"))?;
        validate_height(height_m)?;
        let mut bindings = BTreeMap::new();
        for (key, c) in &self.cameras {
            if addition
                .as_ref()
                .is_some_and(|a| *key != a.target && !a.profiles.contains_key(key))
            {
                continue;
            }
            if !c.locked
                || self
                    .registry
                    .get(*key)
                    .is_none_or(|e| matches!(e.state(), State::Disconnected | State::Suspended))
            {
                continue;
            }
            let configuration = self.current_configuration(*key)?;
            let known = self
                .intrinsic_profiles
                .get(key)
                .filter(|p| p.valid_for(&configuration))
                .map(|p| p.intrinsics)
                .or_else(|| {
                    self.board_profiles
                        .get(key)
                        .filter(|p| p.check_current(&configuration).is_ok())
                        .map(|p| p.intrinsics)
                })
                .or_else(|| {
                    self.profiles
                        .get(key)
                        .filter(|p| {
                            p.check_current(&configuration).is_ok()
                                && p.body_anchored.as_ref().is_none_or(|m| {
                                    !m.assumed_fov && m.focal_relative_std.is_some()
                                })
                        })
                        .map(|p| p.intrinsics)
                });
            bindings.insert(
                *key,
                Binding {
                    configuration,
                    epoch: c.epoch,
                    session: c.session,
                    known,
                },
            );
        }
        if let Some(a) = &addition
            && (bindings.len() != a.profiles.len() + 1
                || !bindings.contains_key(&a.target)
                || a.profiles.iter().any(|(key, p)| {
                    self.validate_profile(*key, p).is_err()
                        || self.cameras.get(key).is_none_or(|c| c.stale)
                }))
        {
            return Err(Error::Invalid(
                "参照カメラと追加カメラの接続・校正を確認してください",
            ));
        }
        let generation = self.body_generation.wrapping_add(1);
        let session = if addition.is_some() {
            Session::start_with_addition(
                self.config.clone(),
                height_m,
                generation,
                bindings,
                self.stop.clone(),
                addition,
            )?
        } else {
            Session::start(
                self.config.clone(),
                height_m,
                generation,
                bindings,
                self.stop.clone(),
            )?
        };
        if let Some(s) = self.body_session.replace(session) {
            s.cancel();
        }
        self.body_generation = generation;
        self.config.body_height_m = Some(height_m);
        Ok(())
    }
}
fn summary(r: &BodyAnchoredReport) -> Value {
    json!({"passed":r.passed,"confidence":r.confidence,"cross_camera":r.cross_camera,
        "monocular":r.monocular,"assumed_fov":r.assumed_fov,"bone_length_relative_mad":r.bone_length_relative_mad,
        "world":r.world,"world_evidence":r.world_evidence,"optimization":r.optimization,
        "failed_gates":r.failed_gates,
        "cameras":r.cameras.iter().map(|c|json!({"key":format!("{}:{}",c.camera.device.0,c.camera.index),
            "holdout_median_px":c.holdout.median_px,"holdout_p95_px":c.holdout.p95_px,"lag_ms":c.lag_s*1000.0,
            "focal_relative_std":c.focal_relative_std})).collect::<Vec<_>>()})
}
