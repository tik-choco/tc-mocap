//! Single owner of fusion, registry, and alignment state.
use crate::{Config, Error, Result, config::VrSource, steamvr};
use mocap_body_fusion::{BodyFusion, FusionConfig};
use mocap_calibration::{
    profile::{CalibrationProfile, CalibrationWorld},
    vr_alignment::{self, AlignmentReport, ContactPoint, ControllerTip, RigidTransform},
};
use mocap_camera_registry::{Event, Registry, State, ValidationEvidence};
use mocap_core::*;
use mocap_diagnostics::{Histogram, Metrics};
use mocap_vrchat_bridge::{OscTarget, osc_out::OscTrackerSink};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{
        Arc, RwLock,
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc,
    },
    time::{Duration, Instant},
};
use tokio::sync::oneshot;
#[path = "align.rs"]
pub(crate) mod align;
#[path = "body_calib.rs"]
pub(crate) mod body_calib;
#[cfg(test)]
#[path = "body_calib_tests.rs"]
mod body_calib_tests;
#[path = "calib.rs"]
pub(crate) mod calib;
#[path = "placement.rs"]
mod placement;
#[path = "preview.rs"]
pub(crate) mod preview;
#[cfg(test)]
#[path = "steamvr_tests.rs"]
mod steamvr_tests;
#[path = "vr_calib.rs"]
pub(crate) mod vr_calib;
#[cfg(test)]
#[path = "vr_calib_tests.rs"]
mod vr_calib_tests;
#[path = "vr_space.rs"]
mod vr_space;
use mocap_calibration::{
    auto_alignment::AutoAlignReport,
    monitor::{MonitorStatus, MonitorUpdate},
    profile::CameraConfiguration,
};

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct AlignmentStart {
    pub tip_offset_m: [f64; 3],
    pub points: Vec<AlignmentPoint>,
    pub validation_point_ids: Vec<String>,
}
#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct AlignmentPoint {
    pub id: String,
    pub board_xyz_m: [f64; 3],
}
pub(crate) struct Collection {
    pub generation: u64,
    input: AlignmentStart,
    samples: BTreeMap<String, Vec<Pose3>>,
    counts: BTreeMap<String, [usize; 2]>,
    seen: BTreeSet<(String, usize, i64)>,
}
impl Collection {
    fn progress(&self) -> Value {
        let minimum = vr_alignment::AlignmentConfig::default().min_samples_per_point;
        let ready = self
            .input
            .points
            .iter()
            .all(|p| self.samples.get(&p.id).is_some_and(|s| s.len() >= minimum));
        let points: Vec<_> = self
            .input
            .points
            .iter()
            .map(|p| {
                let counts = self.counts.get(&p.id).copied().unwrap_or_default();
                json!({"id":p.id,"board_xyz_m":p.board_xyz_m,
                "validation":self.input.validation_point_ids.contains(&p.id),
                "samples_left":counts[0],"samples_right":counts[1]})
            })
            .collect();
        json!({"points":points,"ready":ready})
    }
}
pub(crate) enum Action {
    GetVmc,
    GetSteamVr,
    SetVrSource(VrSource, bool),
    SetVmc(crate::vmc::Settings),
    SetOsc(bool),
    DemoCalibrate,
    StartBodyCalibration(f64),
    AddBodyCamera(CameraKey),
    GetBodyCalibration(oneshot::Sender<Result<body_calib::Session>>),
    CancelBodyCalibration,
    CommitBodyCalibration(u64, Vec<CalibrationProfile>),
    StartVrCalibration,
    GetVrCalibration(oneshot::Sender<Result<vr_calib::Session>>),
    CancelVrCalibration,
    CommitVrCalibration(u64, Vec<CalibrationProfile>),
    ManualFloor(f64),
    BoardFloor(CameraKey),
    CommitIntrinsic(CameraKey, u64, calib::IntrinsicProfile),
    RestoreIntrinsic(calib::IntrinsicProfile),
    CameraControls(CameraKey, mocap_capture::ControlLocks),
    CameraConfiguration(CameraConfiguration),
    CurrentConfiguration(CameraKey, oneshot::Sender<Result<CameraConfiguration>>),
    StartCalibration(
        CameraKey,
        mocap_calibration::board::Board,
        crate::device_tx::DeviceSender,
        oneshot::Sender<Result<calib::Session>>,
    ),
    GetCalibration(CameraKey, oneshot::Sender<Result<calib::Session>>),
    CommitCalibration(CameraKey, u64, Box<CalibrationProfile>),
    CancelCalibration(CameraKey),
    StartAutoAlignment,
    TakeAutoAlignment(oneshot::Sender<Result<align::Collection>>),
    CommitAutoAlignment(u64, Box<AutoAlignReport>),
    CancelAlignment,
    Import(CameraKey, Box<CalibrationProfile>),
    Restore(Box<CalibrationProfile>),
    Delete(CameraKey),
    Suspend(CameraKey),
    Resume(CameraKey),
    StartAlignment(AlignmentStart),
    SampleAlignment(String, VrDevice),
    TakeAlignment(oneshot::Sender<Result<Collection>>),
    CommitAlignment(u64, Box<AlignmentReport>),
    Barrier,
    CameraReady(CameraKey, SessionId, CameraEpoch, ClockId, bool),
    CameraLost(CameraKey),
    CameraInvalid(CameraKey),
    ClockStatus(CameraKey, Option<f64>),
}
pub(crate) struct Request {
    pub action: Action,
    pub reply: Option<oneshot::Sender<Result<Value>>>,
}
pub(crate) enum Input {
    Observation(Pose2DObservation),
    // None is the synthetic input, which is accepted only in demo mode.
    Vr(Option<VrSource>, VrPoseSample),
    Calibration(CalibrationCorners),
}
/// Board corners detected in one frame (on the phone or from a USB frame), on the host clock.
/// Integration point for the calibration session; never carries image data.
#[allow(dead_code)]
pub(crate) struct CalibrationCorners {
    pub key: CameraKey,
    pub time: HostTime,
    pub board_id: String,
    pub corners: Vec<(u32, f64, f64)>,
}
#[derive(Clone)]
pub(crate) struct Control {
    pub preview_requested: Arc<AtomicU64>,
    pub preview: Arc<RwLock<Option<(HostTime, Value)>>>,
    pub commands: mpsc::SyncSender<Request>,
    pub input: mpsc::SyncSender<Input>,
    pub output: Arc<AtomicBool>,
    pub stop: Arc<AtomicBool>,
    pub ticks: Arc<AtomicU64>,
    pub snapshots: Arc<RwLock<(Value, Value)>>,
    pub device_tx: crate::device_tx::DeviceSender,
}
impl Control {
    pub async fn request(&self, action: Action) -> Result<Value> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .try_send(Request {
                action,
                reply: Some(tx),
            })
            .map_err(|_| Error::Busy)?;
        tokio::time::timeout(Duration::from_secs(2), rx)
            .await
            .map_err(|_| Error::Busy)?
            .map_err(|_| Error::Stopped)?
    }
    pub fn notify(&self, action: Action) -> bool {
        if self
            .commands
            .try_send(Request {
                action,
                reply: None,
            })
            .is_err()
        {
            tracing::warn!("lifecycle queue full");
            return false;
        }
        true
    }
}
struct Camera {
    session: SessionId,
    epoch: CameraEpoch,
    clock: ClockId,
    locked: bool,
    last: Option<HostTime>,
    stale: bool,
    uncertainty_ns: Option<f64>,
}
struct Engine {
    vmc: crate::vmc::Output,
    steamvr: Option<steamvr::Output>,
    vr_source_changed_at: Option<HostTime>,
    source_recalibration_required: bool,
    osc_enabled: bool,
    preview_tick: Option<HostTime>,
    preview_views: BTreeMap<CameraKey, Pose2DObservation>,
    preview_lift: preview::LiftState,
    intrinsic_profiles: BTreeMap<CameraKey, calib::IntrinsicProfile>,
    board_profiles: BTreeMap<CameraKey, CalibrationProfile>,
    board_epochs: BTreeMap<CameraKey, CameraEpoch>,
    body_session: Option<body_calib::Session>,
    body_generation: u64,
    vr_session: Option<vr_calib::Session>,
    vr_generation: u64,
    space: vr_space::SpaceGuard,
    space_status: Option<vr_space::SpaceStatus>,
    space_tick: Option<HostTime>,
    floor_y: Option<f64>,
    constraints: BTreeMap<CameraKey, Value>,
    configurations: BTreeMap<CameraKey, CameraConfiguration>,
    sessions: BTreeMap<CameraKey, calib::Session>,
    calibration_generation: u64,
    geometry: Option<calib::GeometryWorker>,
    geometry_generation: u64,
    monitor_generations: BTreeMap<CameraKey, u64>,
    monitors: BTreeMap<CameraKey, MonitorUpdate>,
    geometry_tick: Option<HostTime>,
    stop: Arc<AtomicBool>,
    auto_collecting: Option<align::Collection>,
    auto_report: Option<AutoAlignReport>,
    alignment_method: Option<&'static str>,
    previous_alignment: Option<(
        Option<AlignmentReport>,
        Option<AutoAlignReport>,
        Option<&'static str>,
    )>,
    config: Config,
    fusion: BodyFusion,
    registry: Registry,
    profiles: BTreeMap<CameraKey, CalibrationProfile>,
    cameras: BTreeMap<CameraKey, Camera>,
    installed: BTreeSet<CameraKey>,
    vr: [Option<VrPoseSample>; 3],
    alignment: Option<AlignmentReport>,
    collecting: Option<Collection>,
    contact_progress: Option<Value>,
    placement: placement::Assistance,
    alignment_invalid: bool,
    alignment_error: Option<&'static str>,
    alignment_generation: u64,
    metrics: Metrics,
    steps: Histogram,
}
impl Engine {
    fn new(config: Config) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let geometry = calib::GeometryWorker::start(stop.clone()).ok();
        Self {
            vmc: crate::vmc::Output::new(&config),
            steamvr: None,
            vr_source_changed_at: None,
            source_recalibration_required: false,
            osc_enabled: true,
            preview_tick: None,
            preview_views: BTreeMap::new(),
            preview_lift: preview::LiftState::default(),
            intrinsic_profiles: BTreeMap::new(),
            board_profiles: BTreeMap::new(),
            board_epochs: BTreeMap::new(),
            body_session: None,
            body_generation: 0,
            vr_session: None,
            vr_generation: 0,
            space: vr_space::SpaceGuard::default(),
            space_status: None,
            space_tick: None,
            floor_y: None,
            constraints: BTreeMap::new(),
            configurations: BTreeMap::new(),
            sessions: BTreeMap::new(),
            calibration_generation: 0,
            geometry,
            geometry_generation: 0,
            monitor_generations: BTreeMap::new(),
            monitors: BTreeMap::new(),
            geometry_tick: None,
            stop,
            auto_collecting: None,
            auto_report: None,
            alignment_method: None,
            previous_alignment: None,
            config,
            fusion: BodyFusion::new(FusionConfig::default()),
            registry: Registry::default(),
            profiles: BTreeMap::new(),
            cameras: BTreeMap::new(),
            installed: BTreeSet::new(),
            vr: [None; 3],
            alignment: None,
            collecting: None,
            contact_progress: None,
            placement: placement::Assistance::default(),
            alignment_invalid: false,
            alignment_error: None,
            alignment_generation: 0,
            metrics: Metrics::default(),
            steps: Histogram::default(),
        }
    }
    fn apply(&mut self, action: Action) -> Result<Value> {
        let now = HostClock::now();
        match action {
            Action::GetVmc => return Ok(serde_json::to_value(self.vmc.settings())?),
            Action::GetSteamVr => return self.steamvr_status(now),
            Action::SetVrSource(source, running) => {
                if self.config.vr_source == source {
                    return self.steamvr_status(now);
                }
                self.switch_vr_source(source, now)?;
                let gate = self.vr_output_gate(now, self.alignment_transform().is_some(), false);
                if let Some(steamvr) = &mut self.steamvr {
                    steamvr.step(now, running, gate, &[]);
                }
                return self.steamvr_status(now);
            }
            Action::SetVmc(settings) => {
                self.vmc.configure(&mut self.config, settings)?;
                return Ok(serde_json::to_value(self.vmc.settings())?);
            }
            Action::SetOsc(enabled) => self.osc_enabled = enabled,
            Action::DemoCalibrate => {
                if !self.config.demo {
                    return Err(Error::Invalid("デモモードでのみ使用できます"));
                }
                if let Some(session) = self.body_session.take() {
                    session.cancel();
                }
                if let Some(session) = self.vr_session.take() {
                    session.cancel();
                }
                let profiles = crate::demo::profiles(self.config.vr_source)?;
                for p in &profiles {
                    self.validate_profile(p.configuration.camera, p)?;
                }
                self.clear_alignment();
                self.space.reset();
                self.space_status = None;
                self.floor_y = None;
                for p in profiles {
                    self.install_profile(p.configuration.camera, p, now, true);
                }
                self.space
                    .set_manual_floor(Some(0.0))
                    .map_err(Error::Invalid)?;
            }
            Action::StartBodyCalibration(height_m) => {
                self.start_body(Some(height_m), None)?;
            }
            Action::AddBodyCamera(key) => self.start_body(None, Some(key))?,
            Action::GetBodyCalibration(reply) => {
                let _ = reply.send(
                    self.body_session
                        .clone()
                        .ok_or(Error::Invalid("身体校正を開始してください")),
                );
            }
            Action::CancelBodyCalibration => {
                if let Some(s) = &self.body_session {
                    s.cancel();
                }
                self.body_generation = self.body_generation.wrapping_add(1);
            }
            Action::CommitBodyCalibration(generation, profiles) => {
                let s = self
                    .body_session
                    .as_ref()
                    .ok_or(Error::Invalid("身体校正が更新されています"))?;
                if s.status()["phase"] != "done" {
                    return Err(Error::Invalid("採用可能な身体校正がありません"));
                }
                if generation != s.generation
                    || s.is_canceled()
                    || profiles.len()
                        != if s.addition.is_some() {
                            1
                        } else {
                            s.bindings.len()
                        }
                {
                    return Err(Error::Invalid("身体校正が更新されています"));
                }
                for (key, b) in s.bindings.iter() {
                    let c = self
                        .cameras
                        .get(key)
                        .ok_or(Error::Invalid("カメラが切断されています"))?;
                    if c.epoch != b.epoch
                        || c.session != b.session
                        || !c.locked
                        || self.current_configuration(*key)? != b.configuration
                    {
                        return Err(Error::Invalid("カメラ設定または接続が変わりました"));
                    }
                    if let Some(a) = &s.addition
                        && *key != a.target
                    {
                        if self.profiles.get(key) != a.profiles.get(key)
                            || !self.installed.contains(key)
                            || c.stale
                        {
                            return Err(Error::Invalid("参照カメラの校正が変わりました"));
                        }
                        continue;
                    }
                    let p = profiles
                        .iter()
                        .find(|p| p.configuration.camera == *key)
                        .ok_or(Error::Invalid("カメラ校正が不足しています"))?;
                    self.validate_profile(*key, p)?;
                    if p.world != CalibrationWorld::BodyFloor {
                        return Err(Error::Invalid("身体基準の校正が必要です"));
                    }
                }
                let incremental = s.addition.is_some();
                if incremental {
                    for p in &profiles {
                        self.check_world(p, Some(p.configuration.camera))?;
                    }
                }
                for p in &profiles {
                    calib::persist(&self.config, p)?;
                }
                if !incremental {
                    let keys: Vec<_> = self.installed.iter().copied().collect();
                    for k in keys {
                        self.remove(k);
                    }
                    self.clear_alignment();
                    self.previous_alignment = None;
                    self.space.reset();
                    self.space_status = None;
                    self.floor_y = Some(0.0);
                    self.fusion = BodyFusion::new(FusionConfig::default());
                }
                for p in profiles {
                    self.install_profile(p.configuration.camera, p, now, true);
                }
                if let Some(s) = &self.body_session {
                    s.set_phase("accepted");
                }
            }
            Action::StartVrCalibration => {
                if self.body_busy() {
                    return Err(Error::Busy);
                }
                if self.vr_session.as_ref().is_some_and(|s| {
                    matches!(s.status()["phase"].as_str(), Some("collecting" | "solving"))
                }) || !self.sessions.is_empty()
                {
                    return Err(Error::Busy);
                }
                let mut bindings = BTreeMap::new();
                for (key, c) in &self.cameras {
                    if !c.locked
                        || self.registry.get(*key).is_none_or(|e| {
                            matches!(e.state(), State::Disconnected | State::Suspended)
                        })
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
                        });
                    bindings.insert(
                        *key,
                        vr_calib::Binding {
                            configuration,
                            epoch: c.epoch,
                            session: c.session,
                            known,
                        },
                    );
                }
                let retained = if self.vr_world()
                    && !self.space_status.as_ref().is_some_and(|s| {
                        s.monitor.state == vr_space::MonitorState::RecalibrationRequired
                    })
                    && bindings.keys().any(|key| !self.installed.contains(key))
                {
                    self.installed
                        .iter()
                        .filter_map(|k| self.profiles.get(k).map(|p| (*k, p.clone())))
                        .collect()
                } else {
                    BTreeMap::new()
                };
                bindings.retain(|key, _| !retained.contains_key(key));
                if let Some(s) = self.vr_session.take() {
                    s.cancel();
                }
                self.vr_generation = self.vr_generation.wrapping_add(1);
                self.vr_session = Some(vr_calib::Session::start_in_world(
                    self.config.clone(),
                    self.vr_generation,
                    bindings,
                    retained,
                    self.stop.clone(),
                )?);
            }
            Action::GetVrCalibration(reply) => {
                let _ = reply.send(
                    self.vr_session
                        .clone()
                        .ok_or(Error::Invalid("VR校正を開始してください")),
                );
            }
            Action::CancelVrCalibration => {
                if let Some(s) = self.vr_session.take() {
                    s.cancel();
                }
                self.vr_generation = self.vr_generation.wrapping_add(1);
            }
            Action::CommitVrCalibration(generation, profiles) => {
                let s = self
                    .vr_session
                    .as_ref()
                    .ok_or(Error::Invalid("VR校正が更新されています"))?;
                if generation != s.generation
                    || s.is_canceled()
                    || profiles.len() != s.bindings.len()
                {
                    return Err(Error::Invalid("VR校正が更新されています"));
                }
                let incremental = !s.retained.is_empty();
                if incremental
                    && (self.installed.len() != s.retained.len()
                        || s.retained.iter().any(|(k, p)| {
                            !self.installed.contains(k) || self.profiles.get(k) != Some(p)
                        })
                        || self.space_status.as_ref().is_some_and(|s| {
                            s.monitor.state == vr_space::MonitorState::RecalibrationRequired
                        }))
                {
                    return Err(Error::Invalid(
                        "既存のVR空間が変更されています。再校正してください",
                    ));
                }
                for (key, b) in s.bindings.iter() {
                    let c = self
                        .cameras
                        .get(key)
                        .ok_or(Error::Invalid("カメラが切断されています"))?;
                    if c.epoch != b.epoch
                        || c.session != b.session
                        || !c.locked
                        || self.current_configuration(*key)? != b.configuration
                    {
                        return Err(Error::Invalid("カメラ設定または接続が変わりました"));
                    }
                    let p = profiles
                        .iter()
                        .find(|p| p.configuration.camera == *key)
                        .ok_or(Error::Invalid("カメラ校正が不足しています"))?;
                    self.validate_profile(*key, p)?;
                    if p.world != CalibrationWorld::Vr {
                        return Err(Error::Invalid("VR世界の校正が必要です"));
                    }
                    if incremental {
                        self.check_world(p, Some(*key))?;
                    }
                }
                let previous_space = self.space_status.clone();
                for p in &profiles {
                    calib::persist(&self.config, p)?;
                }
                if !incremental {
                    let keys: Vec<_> = self.installed.iter().copied().collect();
                    for k in keys {
                        self.remove(k);
                    }
                    self.clear_alignment();
                    self.previous_alignment = None;
                    self.space.reset();
                    self.space_status = None;
                    self.floor_y = None;
                }
                for p in profiles {
                    self.install_profile(p.configuration.camera, p, now, true);
                }
                if incremental {
                    self.space_status = previous_space;
                }
                if let Some(s) = &self.vr_session {
                    s.set_phase("accepted");
                }
            }
            Action::ManualFloor(height) => {
                self.space.set_manual_floor(Some(height)).map_err(|_| {
                    Error::Invalid("床の高さはVR原点から±100m以内の数値で指定してください")
                })?;
            }
            Action::BoardFloor(key) => {
                if self
                    .cameras
                    .get(&key)
                    .is_none_or(|c| c.stale || self.board_epochs.get(&key) != Some(&c.epoch))
                {
                    return Err(Error::Invalid(
                        "同じ撮影状態で床ボードを校正し直してください",
                    ));
                }
                let board = self
                    .board_profiles
                    .get(&key)
                    .ok_or(Error::Invalid("同じカメラの床ボード校正がありません"))?;
                let vr = self
                    .profiles
                    .get(&key)
                    .filter(|p| p.world == CalibrationWorld::Vr)
                    .ok_or(Error::Invalid("VR校正を先に完了してください"))?;
                board
                    .check_current(&vr.configuration)
                    .map_err(|_| Error::Invalid("ボード校正とカメラ設定が一致しません"))?;
                let rotation = vr.extrinsics.rotation.inverse() * board.extrinsics.rotation;
                if (rotation * Vec3::y()).dot(&Vec3::y()) < 5_f64.to_radians().cos() {
                    return Err(Error::Invalid("床ボードの傾きが大きすぎます"));
                }
                let origin = vr
                    .extrinsics
                    .camera_to_world(&Point3::from(board.extrinsics.translation));
                self.space
                    .set_board_floor(Some(origin.y))
                    .map_err(|_| Error::Invalid("床ボードの高さが利用できる範囲を超えています"))?;
            }
            Action::CommitIntrinsic(key, generation, p) => {
                let s = self
                    .sessions
                    .get(&key)
                    .filter(|s| s.generation == generation && !s.is_canceled())
                    .ok_or(Error::Invalid("校正収集が更新されています"))?;
                if self.cameras.get(&key).is_none_or(|c| c.epoch != s.epoch)
                    || !p.valid_for(&self.current_configuration(key)?)
                {
                    return Err(Error::Invalid("カメラ設定が変わりました"));
                }
                self.intrinsic_profiles.insert(key, p);
                if let Some(s) = self.sessions.remove(&key) {
                    s.cancel();
                }
                if let Some(c) = self.cameras.get(&key) {
                    self.lifecycle(key, c.session, c.epoch, c.clock, c.locked, now);
                    self.activate(key, now);
                }
            }
            Action::RestoreIntrinsic(p) => {
                if p.valid_for(&p.configuration) {
                    self.intrinsic_profiles
                        .entry(p.configuration.camera)
                        .or_insert(p);
                }
            }
            Action::CameraControls(key, locks) => {
                let constraints: Vec<_> = [
                    (locks.focus_locked, "focus_unlocked"),
                    (locks.exposure_locked, "exposure_unlocked"),
                    (locks.white_balance_locked, "white_balance_unlocked"),
                ]
                .into_iter()
                .filter_map(|(locked, name)| (locked != Some(true)).then_some(name))
                .collect();
                self.constraints.insert(key, json!(constraints));
            }
            Action::CameraConfiguration(configuration) => {
                let key = configuration.camera;
                self.configurations.insert(key, configuration);
                if let Some(profile) = self.profiles.get(&key)
                    && self
                        .current_configuration(key)
                        .is_ok_and(|c| profile.check_current(&c).is_err())
                {
                    self.invalidate(key, now);
                }
            }
            Action::CurrentConfiguration(key, reply) => {
                let _ = reply.send(self.current_configuration(key));
            }
            Action::StartCalibration(key, board, device_tx, reply) => {
                let result = (|| -> Result<calib::Session> {
                    if self.body_busy()
                        || self.vr_session.as_ref().is_some_and(|s| {
                            matches!(
                                s.status()["phase"].as_str(),
                                Some("collecting" | "solving" | "review")
                            )
                        })
                    {
                        return Err(Error::Busy);
                    }
                    if self.sessions.contains_key(&key) {
                        return Err(Error::Busy);
                    }
                    let configuration = self.current_configuration(key)?;
                    let c = self
                        .cameras
                        .get(&key)
                        .ok_or(Error::Invalid("カメラが見つかりません"))?;
                    self.calibration_generation = self.calibration_generation.wrapping_add(1);
                    let session = calib::Session::start(
                        configuration,
                        board,
                        c.epoch,
                        self.calibration_generation,
                        device_tx,
                        self.stop.clone(),
                    )?;
                    if self.registry.apply(key, Event::UserSuspend, now).is_err() {
                        session.cancel();
                        return Err(Error::Invalid("カメラを校正状態へ移行できません"));
                    }
                    self.remove(key);
                    self.sessions.insert(key, session.clone());
                    Ok(session)
                })();
                let _ = reply.send(result);
            }
            Action::GetCalibration(key, reply) => {
                let _ = reply.send(
                    self.sessions
                        .get(&key)
                        .cloned()
                        .ok_or(Error::Invalid("校正収集を開始してください")),
                );
            }
            Action::CancelCalibration(key) => {
                if let Some(session) = self.sessions.remove(&key) {
                    session.cancel();
                }
                if let Some(c) = self.cameras.get(&key) {
                    self.lifecycle(key, c.session, c.epoch, c.clock, c.locked, now);
                    self.activate(key, now);
                }
            }
            Action::CommitCalibration(key, generation, profile) => {
                let session = self
                    .sessions
                    .get(&key)
                    .ok_or(Error::Invalid("校正収集が更新されています"))?;
                if session.generation != generation
                    || session.is_canceled()
                    || self
                        .cameras
                        .get(&key)
                        .is_none_or(|c| c.epoch != session.epoch)
                {
                    return Err(Error::Invalid("校正収集が更新されています"));
                }
                self.validate_profile(key, &profile)?;
                let retain_vr = self
                    .profiles
                    .get(&key)
                    .is_some_and(|p| p.world == CalibrationWorld::Vr);
                if !retain_vr {
                    self.check_world(&profile, Some(key))?;
                }
                if let Some(session) = self.sessions.remove(&key) {
                    session.cancel();
                }
                if retain_vr {
                    self.board_profiles.insert(key, *profile);
                    if let Some(c) = self.cameras.get(&key) {
                        self.board_epochs.insert(key, c.epoch);
                    }
                    if let Some(c) = self.cameras.get(&key) {
                        self.lifecycle(key, c.session, c.epoch, c.clock, c.locked, now);
                        self.activate(key, now);
                    }
                    return Ok(json!({"ok":true,"retained_vr_profile":true}));
                }
                self.install_profile(key, *profile, now, true);
            }
            Action::StartAutoAlignment => {
                self.require_board_world()?;
                self.begin_alignment();
                self.alignment_method = Some("auto");
                self.auto_collecting = Some(align::Collection::new(self.alignment_generation)?);
            }
            Action::TakeAutoAlignment(reply) => {
                self.alignment_invalid = true;
                let _ = reply.send(
                    self.auto_collecting
                        .take()
                        .ok_or(Error::Invalid("自動整列の収集を開始してください")),
                );
            }
            Action::CommitAutoAlignment(generation, mut report) => {
                if generation != self.alignment_generation || !report.passed {
                    return Err(Error::Invalid(
                        "自動整列が更新されたか品質を満たしていません",
                    ));
                }
                report.vr_source = self.config.vr_source;
                self.auto_report = Some(*report);
                self.previous_alignment = None;
                self.alignment_invalid = false;
                self.alignment_method = Some("auto");
            }
            Action::CancelAlignment => {
                let previous = self.previous_alignment.take();
                self.clear_alignment();
                self.alignment_method = None;
                if let Some((contact, auto, method)) = previous {
                    self.alignment = contact;
                    self.auto_report = auto;
                    self.alignment_method = method;
                }
            }
            Action::Import(key, profile) => {
                self.validate_profile(key, &profile)?;
                self.check_world(&profile, Some(key))?;
                self.install_profile(key, *profile, now, false);
            }
            Action::Restore(profile) => {
                profile
                    .validate()
                    .map_err(|_| Error::Invalid("保存された校正が不正です"))?;
                if Self::different_source(&profile, self.config.vr_source) {
                    self.source_recalibration_required |= self.profiles.is_empty();
                    return Err(Error::Invalid("保存された校正のVR入力元が一致しません"));
                }
                let key = profile.configuration.camera;
                if self.profiles.contains_key(&key)
                    || self.sessions.contains_key(&key)
                    || self.vr_session.is_some()
                    || self.body_session.is_some()
                {
                    return Err(Error::Busy);
                }
                if self.current_configuration(key).is_ok() {
                    self.validate_profile(key, &profile)?;
                }
                self.check_world(&profile, Some(key))?;
                self.install_profile(key, *profile, now, false);
                // A restored floor reference has no evidence of the current
                // physical camera pose, even when its sensor settings match.
                self.board_epochs.remove(&key);
            }
            Action::Delete(key) => {
                self.cancel_vr_for(key);
                if let Some(session) = self.sessions.remove(&key) {
                    session.cancel();
                }
                self.profiles.remove(&key);
                self.intrinsic_profiles.remove(&key);
                self.board_profiles.remove(&key);
                self.board_epochs.remove(&key);
                self.remove(key);
                if let Some(c) = self.cameras.get_mut(&key) {
                    c.stale = true;
                }
            }
            Action::Suspend(key) => {
                self.cancel_vr_for(key);
                self.registry
                    .apply(key, Event::UserSuspend, now)
                    .map_err(|_| Error::Invalid("カメラが見つかりません"))?;
                self.remove(key);
            }
            Action::Resume(key) => {
                let c = self
                    .cameras
                    .get(&key)
                    .ok_or(Error::Invalid("カメラが見つかりません"))?;
                let (session, epoch, clock, locked) = (c.session, c.epoch, c.clock, c.locked);
                self.lifecycle(key, session, epoch, clock, locked, now);
                self.activate(key, now);
            }
            Action::CameraReady(key, session, epoch, clock, locked) => {
                if self.cameras.len() >= 32 && !self.cameras.contains_key(&key) {
                    return Err(Error::Busy);
                }
                let changed = self.cameras.get(&key).is_some_and(|c| {
                    c.epoch != epoch
                        || c.session != session
                        || (c.clock != clock && c.clock != ClockId(0))
                });
                let relocked = locked && self.cameras.get(&key).is_some_and(|c| !c.locked);
                if changed {
                    self.cancel_vr_for(key);
                    if let Some(session) = self.sessions.remove(&key) {
                        session.cancel();
                    }
                    self.abort_auto_alignment();
                    self.remove(key);
                    if let Some(c) = self.cameras.get_mut(&key) {
                        c.stale = true;
                    }
                    let _ = self
                        .registry
                        .apply(key, Event::GeometryChanged { epoch }, now);
                }
                self.cameras
                    .entry(key)
                    .and_modify(|c| {
                        c.session = session;
                        c.epoch = epoch;
                        c.clock = clock;
                        c.locked = locked;
                    })
                    .or_insert(Camera {
                        session,
                        epoch,
                        clock,
                        locked,
                        last: None,
                        stale: false,
                        uncertainty_ns: None,
                    });
                if self.registry.get(key).is_none()
                    || (relocked
                        && self
                            .registry
                            .get(key)
                            .is_some_and(|e| e.state() != State::Suspended))
                    || self
                        .registry
                        .get(key)
                        .is_some_and(|e| matches!(e.state(), State::Disconnected))
                {
                    self.lifecycle(key, session, epoch, clock, locked, now);
                } else if locked
                    && self
                        .registry
                        .get(key)
                        .is_some_and(|e| e.state() == State::TimeSyncing)
                {
                    let _ = self.registry.apply(key, Event::ClockLocked { clock }, now);
                }
                if !locked {
                    self.remove(key);
                }
                if self.cameras.get(&key).is_some_and(|c| c.stale) {
                    self.invalidate(key, now);
                }
                self.activate(key, now);
            }
            Action::CameraLost(key) => {
                self.cancel_vr_for(key);
                self.board_epochs.remove(&key);
                self.abort_auto_alignment();
                if let Some(session) = self.sessions.remove(&key) {
                    session.cancel();
                }
                self.remove(key);
                let _ = self.registry.apply(key, Event::Lost, now);
                if let Some(c) = self.cameras.get_mut(&key) {
                    c.locked = false;
                    c.stale = true;
                }
            }
            Action::CameraInvalid(key) => self.invalidate(key, now),
            Action::ClockStatus(key, uncertainty) => {
                if let Some(c) = self.cameras.get_mut(&key) {
                    c.uncertainty_ns = uncertainty;
                }
            }
            Action::StartAlignment(input) => {
                self.require_board_world()?;
                let ids: BTreeSet<_> = input.points.iter().map(|p| &p.id).collect();
                if !(4..=32).contains(&input.points.len())
                    || ids.len() != input.points.len()
                    || input.validation_point_ids.is_empty()
                    || input
                        .validation_point_ids
                        .iter()
                        .collect::<BTreeSet<_>>()
                        .len()
                        != input.validation_point_ids.len()
                    || input.validation_point_ids.len() + 3 > input.points.len()
                    || input
                        .validation_point_ids
                        .iter()
                        .any(|id| !ids.contains(id))
                    || input
                        .tip_offset_m
                        .iter()
                        .any(|v| !v.is_finite() || v.abs() > 1.0)
                    || input.points.iter().any(|p| {
                        p.id.is_empty()
                            || p.id.len() > 64
                            || p.board_xyz_m
                                .iter()
                                .any(|v| !v.is_finite() || v.abs() > 100.0)
                    })
                {
                    return Err(Error::Invalid("整列点または先端オフセットが不正です"));
                }
                self.begin_alignment();
                self.alignment_method = Some("contact");
                self.collecting = Some(Collection {
                    generation: self.alignment_generation,
                    input,
                    samples: BTreeMap::new(),
                    counts: BTreeMap::new(),
                    seen: BTreeSet::new(),
                });
            }
            Action::SampleAlignment(id, hand) => {
                let hand_index = match hand {
                    VrDevice::LeftWrist => 0,
                    VrDevice::RightWrist => 1,
                    VrDevice::Head => return Err(Error::Invalid("手首を指定してください")),
                };
                let sample = self.vr[vr_index(hand)]
                    .filter(|p| {
                        (0.0..0.1).contains(&now.secs_since(p.received_at))
                            && p.pose
                                .position
                                .iter()
                                .chain(p.pose.rotation.coords.iter())
                                .all(|v| v.is_finite())
                            && (p.pose.rotation.norm() - 1.0).abs() <= 1e-6
                    })
                    .ok_or(Error::Invalid("新しい手首姿勢が届いていません"))?;
                let c = self
                    .collecting
                    .as_mut()
                    .ok_or(Error::Invalid("整列収集を開始してください"))?;
                if !c.input.points.iter().any(|p| p.id == id)
                    || c.samples.get(&id).is_some_and(|s| s.len() >= 128)
                    || !c
                        .seen
                        .insert((id.clone(), hand_index, sample.received_at.0))
                {
                    return Err(Error::Invalid(
                        "整列点が不正、または同じ姿勢を再利用しています",
                    ));
                }
                c.counts.entry(id.clone()).or_default()[hand_index] += 1;
                c.samples.entry(id).or_default().push(sample.pose);
            }
            Action::TakeAlignment(reply) => {
                let collection = self.collecting.take();
                if let Some(c) = &collection {
                    self.contact_progress = Some(c.progress());
                    self.alignment_invalid = true;
                }
                let _ = reply.send(collection.ok_or(Error::Invalid("整列収集を開始してください")));
            }
            Action::CommitAlignment(generation, mut report) => {
                if generation != self.alignment_generation || !report.passed {
                    return Err(Error::Invalid("整列収集が更新されています"));
                }
                report.vr_source = self.config.vr_source;
                self.alignment = Some(*report);
                self.contact_progress = None;
                self.previous_alignment = None;
                self.alignment_invalid = false;
            }
            Action::Barrier => {}
        }
        Ok(json!({"ok":true}))
    }
    fn remove(&mut self, key: CameraKey) {
        self.space.remove_camera(key);
        if let Some(worker) = &self.geometry {
            let _ = worker.tx.try_send(calib::GeometryCommand::Remove(key));
        }
        self.monitor_generations.remove(&key);
        self.installed.remove(&key);
        self.placement.remove(key);
        self.fusion.remove_camera(key);
    }
    fn invalidate(&mut self, key: CameraKey, now: HostTime) {
        self.cancel_vr_for(key);
        self.board_epochs.remove(&key);
        self.abort_auto_alignment();
        self.remove(key);
        if let Some(c) = self.cameras.get_mut(&key) {
            c.stale = true;
        }
        if let Some(c) = self.cameras.get(&key)
            && self
                .registry
                .get(key)
                .is_none_or(|e| e.state() != State::Suspended)
        {
            let (session, epoch, clock, locked) = (c.session, c.epoch, c.clock, c.locked);
            self.lifecycle(key, session, epoch, clock, locked, now);
            if locked {
                let revision = self.profiles.get(&key).map_or(1, |p| p.intrinsics.revision);
                let _ = self
                    .registry
                    .apply(key, Event::CalibrationReady { revision }, now);
                let _ = self.registry.apply(key, Event::ValidationFailed, now);
            }
        }
    }
    fn lifecycle(
        &mut self,
        key: CameraKey,
        session: SessionId,
        epoch: CameraEpoch,
        clock: ClockId,
        locked: bool,
        now: HostTime,
    ) {
        let _ = self.registry.remove(key);
        let _ = self.registry.register(key, now);
        for event in [
            Event::PairingStarted,
            Event::Authorized { session, epoch },
            Event::WarmupStarted,
            Event::FramesFlowing,
        ] {
            let _ = self.registry.apply(key, event, now);
        }
        if locked {
            let _ = self.registry.apply(key, Event::ClockLocked { clock }, now);
        }
    }
    fn activate(&mut self, key: CameraKey, now: HostTime) {
        let (Some(c), Some(p)) = (self.cameras.get(&key), self.profiles.get(&key)) else {
            return;
        };
        if !c.locked
            || c.stale
            || self.sessions.contains_key(&key)
            || self
                .registry
                .get(key)
                .is_some_and(|e| e.state() == State::Suspended)
        {
            return;
        }
        if self.current_configuration(key).is_err() || self.validate_profile(key, p).is_err() {
            return;
        }
        if self.check_world(p, Some(key)).is_err() {
            return;
        }
        if self.installed.contains(&key) {
            return;
        }
        let _ = self.registry.apply(
            key,
            Event::CalibrationReady {
                revision: p.intrinsics.revision,
            },
            now,
        );
        let evidence = ValidationEvidence {
            session: c.session,
            epoch: c.epoch,
            clock: c.clock,
            calibration_revision: p.intrinsics.revision,
            network_validated: true,
            session_validated: true,
            epoch_validated: true,
            clock_validated: true,
            calibration_profile_validated: true,
        };
        if self
            .registry
            .apply(key, Event::ValidationPassed { evidence }, now)
            .is_ok()
            && self.fusion.set_camera_epoch(
                key,
                CameraModel {
                    intrinsics: p.intrinsics,
                    extrinsics: p.extrinsics,
                },
                1.0,
                c.epoch,
            )
        {
            self.geometry_generation = self.geometry_generation.wrapping_add(1);
            let Some(worker) = &self.geometry else {
                self.fusion.remove_camera(key);
                return;
            };
            if worker
                .tx
                .try_send(calib::GeometryCommand::Install(
                    key,
                    Box::new(p.clone()),
                    self.geometry_generation,
                ))
                .is_err()
            {
                self.fusion.remove_camera(key);
                return;
            }
            self.monitor_generations
                .insert(key, self.geometry_generation);
            self.monitors.remove(&key);
            self.installed.insert(key);
        }
    }
    fn input(&mut self, input: Input) {
        match input {
            Input::Vr(source, sample) => {
                let expected = (!self.config.demo).then_some(self.config.vr_source);
                if source != expected
                    || self
                        .vr_source_changed_at
                        .is_some_and(|t| sample.received_at < t)
                    || self.vr[vr_index(sample.device)]
                        .is_some_and(|s| s.received_at >= sample.received_at)
                {
                    return;
                }
                if let Some(s) = &self.vr_session {
                    s.vr(sample);
                }
                self.space.vr(&sample);
                if let Some(c) = &mut self.auto_collecting {
                    c.vr(&sample);
                }
                self.vr[vr_index(sample.device)] = Some(sample);
            }
            Input::Calibration(corners) => {
                if let Some(session) = self.sessions.get(&corners.key) {
                    session.corners(corners);
                }
            }
            Input::Observation(mut obs) => {
                let key = obs.camera;
                self.record_preview_view(&obs);
                let Some(c) = self.cameras.get_mut(&key) else {
                    return;
                };
                c.last = Some(obs.received_at);
                if c.epoch != obs.epoch || !c.locked {
                    return;
                }
                if let Some(s) = &self.vr_session
                    && let Some(b) = s.bindings.get(&key)
                {
                    if b.epoch == obs.epoch
                        && b.configuration.resolution == obs.image_size
                        && (0..=50_000_000).contains(&obs.frame_time_uncertainty_ns)
                    {
                        s.observation(&obs);
                    } else {
                        s.fail("camera_or_timestamp_changed");
                    }
                }
                if let Some(s) = &self.body_session
                    && let Some(b) = s.bindings.get(&key)
                {
                    if b.epoch == obs.epoch
                        && b.configuration.resolution == obs.image_size
                        && (0..=50_000_000).contains(&obs.frame_time_uncertainty_ns)
                    {
                        s.observation(&obs);
                    } else {
                        s.fail("camera_or_timestamp_changed");
                    }
                }
                let Some(profile) = self.profiles.get(&key) else {
                    return;
                };
                // Descriptor/frame revision matching is enforced by ingest. The PC
                // owns fitted intrinsics; bind received detections to that local revision.
                obs.intrinsics_revision = profile.intrinsics.revision;
                if profile.intrinsics.size != obs.image_size
                    || profile.intrinsics.revision != obs.intrinsics_revision
                    || c.epoch != obs.epoch
                {
                    c.stale = true;
                    self.invalidate(key, HostClock::now());
                    return;
                }
                let body_lag = profile.body_anchored.as_ref().map(|v| v.lag_s);
                let vr_geometry = profile.vr_anchored.as_ref().map(|v| {
                    (
                        CameraModel {
                            intrinsics: profile.intrinsics,
                            extrinsics: profile.extrinsics,
                        },
                        v.lag_s,
                    )
                });
                if c.locked
                    && !c.stale
                    && self
                        .registry
                        .get(key)
                        .is_some_and(|e| e.state() == State::Disconnected)
                {
                    let (session, epoch, clock) = (c.session, c.epoch, c.clock);
                    self.lifecycle(key, session, epoch, clock, true, HostClock::now());
                    self.activate(key, HostClock::now());
                }
                let weight = self.registry.weight(key, obs.received_at);
                if weight <= 0.0 || !self.installed.contains(&key) {
                    return;
                }
                if let Some((model, lag)) = vr_geometry {
                    self.space.observation(&obs, model, lag);
                    obs.frame_time = obs.frame_time.add_secs(lag);
                }
                if let Some(lag) = body_lag {
                    obs.frame_time = obs.frame_time.add_secs(-lag);
                }
                // Participation changes geometry weight, never model confidence.
                self.fusion.set_camera_weight(key, f64::from(weight));
                let metrics = self.metrics.camera_mut(key);
                metrics.inference_rate.tick(obs.received_at);
                if let Some(worker) = &self.geometry {
                    let _ = worker
                        .tx
                        .try_send(calib::GeometryCommand::Observation(obs.clone()));
                }
                if self.fusion.push_observation(obs.clone()) {
                    self.placement.observe(obs);
                } else {
                    metrics.rejected_samples.increment();
                }
            }
        }
    }
    fn step(&mut self, control: &Control, sink: &mut OscTrackerSink, target: &OscTarget) {
        let now = HostClock::now();
        let start = Instant::now();
        self.update_space(now);
        self.geometry_updates();
        self.check_auto_alignment(now);
        if self.geometry_tick.is_none_or(|t| {
            now.secs_since(t)
                >= if self.auto_collecting.is_some() {
                    1.0 / 30.0
                } else {
                    0.2
                }
        }) {
            self.geometry_tick = Some(now);
            if let Some(worker) = &self.geometry {
                let _ = worker.tx.try_send(calib::GeometryCommand::Tick(
                    HostTime(now.0.saturating_sub(30_000_000).max(0)),
                    self.auto_collecting.is_some(),
                ));
            }
        }
        let mut lost = Vec::new();
        for (key, camera) in &self.cameras {
            if let Some(last) = camera.last {
                let age = now.secs_since(last);
                let state = self.registry.get(*key).map(|e| e.state());
                if age > 0.3 && self.installed.contains(key) {
                    lost.push(*key);
                    let _ = self.registry.apply(*key, Event::Lost, now);
                } else if age > 0.1 && state == Some(State::Active) {
                    let _ = self.registry.apply(*key, Event::QualityDropped, now);
                } else if age <= 0.1 && state == Some(State::Degraded) {
                    let _ = self.registry.apply(*key, Event::QualityRecovered, now);
                }
            }
        }
        for key in lost {
            self.remove(key);
        }
        for key in &self.installed {
            self.fusion
                .set_camera_weight(*key, f64::from(self.registry.weight(*key, now)));
        }
        if let Some(transform) = self.alignment_transform() {
            let inverse = transform.inverse();
            for sample in self.vr.iter().flatten() {
                let mut mapped = *sample;
                mapped.pose = transform_pose(inverse, mapped.pose);
                self.fusion.push_vr(mapped);
            }
        }
        let mut output = self.fusion.step(now);
        let vmc_transform = if self.body_world() {
            None
        } else {
            self.alignment_transform()
        };
        let vmc_world = !self.installed.is_empty() && (!self.vr_world() || vmc_transform.is_some());
        let vr = mocap_vmc_out::VrOverrides {
            // HMD and normalized head share +Y up/-Z forward. Controller mounting
            // rotations have no calibrated bone mapping; fused wrists still drive arms.
            head: (vmc_transform.is_some())
                .then(|| self.vr[0])
                .flatten()
                .filter(|s| (0. ..=0.08).contains(&now.secs_since(s.received_at)))
                .map(|s| s.pose),
            ..Default::default()
        };
        self.vmc.step(crate::vmc::Input {
            now,
            running: control.output.load(Ordering::Acquire),
            world: vmc_world,
            transform: vmc_transform,
            joints: &output.joints,
            head: output.head,
            hands: output.hands,
            vr: Some(&vr),
        });
        self.update_preview(control, now, &output);
        self.placement.update(
            now,
            &output,
            self.installed.iter().filter_map(|key| {
                (self.registry.weight(*key, now) > 0.0)
                    .then(|| {
                        self.profiles.get(key).map(|p| {
                            (
                                *key,
                                CameraModel {
                                    intrinsics: p.intrinsics,
                                    extrinsics: p.extrinsics,
                                },
                            )
                        })
                    })
                    .flatten()
            }),
        );
        self.steps.record(start.elapsed().as_nanos() as u64);
        let running = control.output.load(Ordering::Acquire);
        let transform = self.alignment_transform();
        let observations = output.trackers.iter().any(|p| {
            p.quality != TrackingQuality::Lost && p.rotation_quality != TrackingQuality::Lost
        });
        let vr_gate = self.vr_output_gate(now, transform.is_some(), observations);
        let mut osc_reason =
            self.osc_gate(running, target.current().ok().flatten().is_some(), vr_gate);
        if running
            && vr_gate.is_none()
            && let Some(transform) = transform
        {
            for tracker in &mut output.trackers {
                tracker.pose = transform_pose(transform, tracker.pose);
            }
        }
        let sending = osc_reason.is_none() && sink.send(now, &output.trackers).is_ok();
        if sending {
            self.metrics.output_rate.tick(now);
        } else if osc_reason.is_none() {
            osc_reason = Some("observations_or_send_unavailable");
        }
        if let Some(steamvr) = &mut self.steamvr {
            steamvr.step(now, running, vr_gate, &output.trackers);
            if steamvr.is_sending() {
                self.metrics.output_rate.tick(now);
            }
        }
        control.ticks.fetch_add(1, Ordering::Relaxed);
        let alignment = if self.vr_world() {
            json!({"state":if self.alignment_transform().is_some(){"valid"}else{"invalid"},"method":"vr_anchored"})
        } else if let Some(a) = &self.alignment {
            json!({"state":"valid","residual_rms_mm":rms(&a.fit_residuals_m)*1000.0,"validation_error_mm":a.validation_residuals_m.iter().copied().fold(0.0,f64::max)*1000.0})
        } else if let Some(a) = &self.auto_report {
            json!({"state":"valid","residual_rms_mm":a.training.rms_m*1000.0,"validation_error_mm":a.validation.max_error_m*1000.0})
        } else {
            json!({"state":if self.collecting.is_some() || self.auto_collecting.is_some(){"collecting"}else if self.alignment_invalid{"invalid"}else{"none"}})
        };
        let mut alignment = alignment;
        if !self.vr_world() {
            alignment["method"] = json!(self.alignment_method);
        }
        alignment["error"] = json!(self.alignment_error);
        alignment["progress"] = self.alignment_progress();
        let cameras:Vec<_>=self.registry.iter().map(|e| {
            let key=e.key();let camera=self.cameras.get(&key);let profile=self.profiles.get(&key);
            let calibration=profile.and_then(|p| p.quality.validation_reprojection.as_ref());
            json!({"key":format!("{}:{}",key.device.0,key.index),"device_id":key.device.0.to_string(),"index":key.index,
                "label":self.camera_label(key),"source":if self.config.demo{"demo"}else if key.device==DeviceId::LOCAL{"usb"}else{"pwa"},"state":format!("{:?}",e.state()),"last_reason":format!("{:?}",e.last_reason()),
                "weight":if camera.is_none_or(|c|c.stale || !c.locked) || profile.is_none(){0.0}else{self.registry.weight(key,now)},"mode":"keypoints_only","constraints":self.constraints.get(&key),
                "capture_fps":null,"inference_fps":null,"freshness_ms":camera.and_then(|c|c.last).map(|t|now.secs_since(t)*1000.0),"inference_p95_ms":null,
                "clock":{"quality":if camera.is_some_and(|c|c.locked){"Locked"}else{"Unsynced"},"uncertainty_ms":camera.and_then(|c|c.uncertainty_ns).map(|v|v/1e6)},
                "monitor":self.monitors.get(&key).map(|m|json!({"status":format!("{:?}",m.status),"ewma_px":m.ewma_px_720*profile.map_or(1.0,|p|f64::from(p.intrinsics.size.height)/720.0)})),
                "calibration":{"method":profile.map(|p|p.method),"world":profile.map(|p|p.world),"state":if self.sessions.contains_key(&key){"collecting"}else if camera.is_some_and(|c|c.stale){"stale"}else if profile.is_some(){"valid"}else{"none"},"session":self.sessions.get(&key).and_then(|s|s.snapshot.try_read().ok().map(|v|v.clone())),"reproj_median_px":calibration.map(|r|r.median_px),"reproj_p95_px":calibration.map(|r|r.p95_px)}})
        }).collect();
        let age = |i: usize| self.vr[i].map(|s| now.secs_since(s.received_at) * 1000.0);
        let status = json!({"demo":self.config.demo,"app_version":env!("CARGO_PKG_VERSION"),"output_enabled":running,"cameras":cameras,
            "trackers":output.trackers.iter().map(|t|json!({"role":format!("{:?}",t.role),"quality":format!("{:?}",t.quality),"rotation_quality":format!("{:?}",t.rotation_quality),"mode":format!("{:?}",t.mode),"observation_age_ms":if t.quality==TrackingQuality::Lost{None}else{Some(t.observation_age_s*1000.0)}})).collect::<Vec<_>>(),
            "vr_input":{"head_age_ms":age(0),"left_wrist_age_ms":age(1),"right_wrist_age_ms":age(2)},
            "vmc":self.vmc.status(now),
            "steamvr":self.steamvr_status(now).unwrap_or(Value::Null),
            "osc":{"enabled":self.osc_enabled,"target":target.current().ok().flatten().map(|a|a.to_string()),"discovered":false,"sending":sending,"rate_hz":self.config.output_rate_hz,"oscquery_advertised":false,
                "disabled_reason":osc_reason},
            "fusion":{"step_p95_ms":self.steps.snapshot().p95 as f64/1e6,"contributing_cameras":self.registry.counts(now).contributing},"alignment":alignment,
            "accuracy":vr_space::accuracy(&output, self.installed.iter().filter(|k| self.registry.weight(**k,now)>0.0 && self.cameras.get(k).is_some_and(|c| c.locked && !c.stale && c.last.is_some_and(|t| (0.0..=0.3).contains(&now.secs_since(t))))).count()),
            "placement":self.placement.status(),
            "body_calibration":self.body_session.as_ref().map(|s|s.status()).unwrap_or(json!({"phase":"idle","progress":[],"result":null,"error":null,"height_m":self.config.body_height_m})),
            "body_height_m":self.config.body_height_m,
            "vr_calibration":self.vr_session.as_ref().map(|s|s.status()).unwrap_or(json!({"phase":"idle","progress":[],"result":null,"error":null})),
            "floor":if self.body_world(){json!({"state":"ready","height_m":0.0,"source":"body","reason":null})}else{self.space_status.as_ref().map(|s|serde_json::to_value(&s.floor).unwrap_or(Value::Null)).unwrap_or(json!({"state":"pending","reason":"feet_not_visible","samples":0,"height_m":null,"source":null}))},
            "vr_space":self.space_status.as_ref().map(|s|serde_json::to_value(&s.monitor).unwrap_or(Value::Null)).unwrap_or(json!({"state":"pending","reason":"need_vr","residual_m":null}))});
        let metrics = self
            .metrics
            .snapshot(now)
            .and_then(|m| serde_json::to_value(m).ok())
            .unwrap_or(Value::Null);
        if let Ok(mut snapshots) = control.snapshots.try_write() {
            *snapshots = (status, metrics);
        }
    }
    fn current_configuration(&self, key: CameraKey) -> Result<CameraConfiguration> {
        self.config
            .camera_configurations
            .iter()
            .find(|c| c.camera == key)
            .or_else(|| self.configurations.get(&key))
            .cloned()
            .ok_or(Error::Invalid("現在のカメラ設定が届いていません"))
    }
    fn validate_profile(&self, key: CameraKey, p: &CalibrationProfile) -> Result<()> {
        if p.configuration.camera != key {
            return Err(Error::Invalid("校正のカメラIDが一致しません"));
        }
        if Self::different_source(p, self.config.vr_source) {
            return Err(Error::Invalid(
                "校正のVR入力元が一致しません。再校正してください",
            ));
        }
        p.validate()
            .map_err(|_| Error::Invalid("校正品質が不足しています"))?;
        p.check_current(&self.current_configuration(key)?)
            .map_err(|_| Error::Invalid("校正と現在のカメラ設定が一致しません"))
    }
    fn install_profile(
        &mut self,
        key: CameraKey,
        p: CalibrationProfile,
        now: HostTime,
        resume: bool,
    ) {
        self.remove(key);
        self.source_recalibration_required = false;
        if p.world == CalibrationWorld::BodyFloor {
            if self.floor_y != Some(0.0) {
                self.fusion = BodyFusion::new(FusionConfig::default());
            }
            self.floor_y = Some(0.0);
        }
        if p.world == CalibrationWorld::Vr {
            self.space_status = None;
        }
        self.monitors.remove(&key);
        if p.world == CalibrationWorld::BoardFloor {
            self.board_profiles.insert(key, p.clone());
            if let Some(c) = self.cameras.get(&key) {
                self.board_epochs.insert(key, c.epoch);
            }
        }
        self.profiles.insert(key, p);
        if let Some(c) = self.cameras.get_mut(&key) {
            c.stale = false;
        }
        if let Some(c) = self.cameras.get(&key)
            && (resume
                || self
                    .registry
                    .get(key)
                    .is_none_or(|e| e.state() != State::Suspended))
        {
            self.lifecycle(key, c.session, c.epoch, c.clock, c.locked, now);
        }
        self.activate(key, now);
    }
    fn clear_alignment(&mut self) {
        self.alignment = None;
        self.auto_report = None;
        self.collecting = None;
        self.contact_progress = None;
        self.auto_collecting = None;
        self.alignment_invalid = false;
        self.alignment_error = None;
        self.alignment_generation = self.alignment_generation.wrapping_add(1);
    }
    fn steamvr_status(&self, now: HostTime) -> Result<Value> {
        self.steamvr
            .as_ref()
            .map(|output| output.status(now))
            .ok_or(Error::Stopped)
    }

    fn different_source(profile: &CalibrationProfile, source: VrSource) -> bool {
        profile.world == CalibrationWorld::Vr && profile.vr_source != source
    }

    fn switch_vr_source(&mut self, source: VrSource, now: HostTime) -> Result<()> {
        if self.config.vr_source == source {
            return Ok(());
        }
        self.config.save_vr_source(source)?;
        self.config.vr_source = source;
        self.vr_source_changed_at = Some(now);
        self.vr = [None; 3];
        self.clear_alignment();
        self.previous_alignment = None;
        self.alignment_method = None;
        if let Some(session) = self.vr_session.take() {
            session.cancel();
        }
        if let Some(session) = self.body_session.take() {
            session.cancel();
        }
        let mismatched: Vec<_> = self
            .profiles
            .iter()
            .filter(|(_, p)| Self::different_source(p, source))
            .map(|(k, _)| *k)
            .collect();
        self.source_recalibration_required |= !mismatched.is_empty();
        for key in mismatched {
            self.profiles.remove(&key);
            self.monitors.remove(&key);
            self.invalidate(key, now);
        }
        self.space.reset();
        self.space_status = None;
        self.space_tick = None;
        self.floor_y = self.body_world().then_some(0.0);
        // Fusion also holds VR priors and predictions in its own history.
        self.fusion = BodyFusion::new(FusionConfig::default());
        for key in &self.installed {
            if let (Some(p), Some(c)) = (self.profiles.get(key), self.cameras.get(key)) {
                self.fusion.set_camera_epoch(
                    *key,
                    CameraModel {
                        intrinsics: p.intrinsics,
                        extrinsics: p.extrinsics,
                    },
                    f64::from(self.registry.weight(*key, now)),
                    c.epoch,
                );
            }
        }
        if let Some(steamvr) = &mut self.steamvr {
            steamvr.set_enabled(source == VrSource::Steamvr, now);
        }
        Ok(())
    }
    fn alignment_progress(&self) -> Value {
        if let Some(c) = &self.auto_collecting {
            c.progress.clone()
        } else if let Some(c) = &self.collecting {
            c.progress()
        } else {
            self.contact_progress.clone().unwrap_or(Value::Null)
        }
    }
    fn begin_alignment(&mut self) {
        if self.previous_alignment.is_none() {
            self.previous_alignment = Some((
                self.alignment.clone(),
                self.auto_report.clone(),
                self.alignment_method,
            ));
        }
        self.clear_alignment();
    }
    fn abort_auto_alignment(&mut self) {
        if self.auto_collecting.take().is_some()
            || (self.alignment_method == Some("auto") && self.alignment_invalid)
        {
            self.alignment_invalid = true;
            self.alignment_generation = self.alignment_generation.wrapping_add(1);
        }
    }
    fn check_auto_alignment(&mut self, now: HostTime) {
        if let Some(error) = self.auto_collecting.as_ref().and_then(|c| c.error(now)) {
            self.abort_auto_alignment();
            self.alignment_error = Some(error);
        }
    }
    fn alignment_transform(&self) -> Option<RigidTransform> {
        if self.body_busy() {
            return None;
        }
        if self.vr_session.as_ref().is_some_and(|s| {
            s.retained.is_empty()
                && matches!(
                    s.status()["phase"].as_str(),
                    Some("collecting" | "solving" | "review")
                )
        }) {
            return None;
        }
        if self.vr_world() {
            return self
                .space_status
                .as_ref()
                .filter(|s| {
                    s.monitor.state == vr_space::MonitorState::Confirmed
                        && s.floor.state == vr_space::FloorState::Ready
                        && self.floor_y.is_some()
                })
                .map(|_| RigidTransform {
                    rotation: Quat::identity(),
                    translation: Vec3::zeros(),
                });
        }
        if self.alignment_invalid {
            return None;
        }
        self.alignment
            .as_ref()
            .filter(|a| a.vr_source == self.config.vr_source)
            .map(|a| a.world_to_vr)
            .or_else(|| {
                self.auto_report
                    .as_ref()
                    .filter(|a| a.vr_source == self.config.vr_source)
                    .map(|a| a.world_to_vr)
            })
    }
    fn vr_output_gate(
        &self,
        now: HostTime,
        aligned: bool,
        observations: bool,
    ) -> Option<&'static str> {
        // The driver streams every SteamVR frame, so silence means it is gone.
        // VRChat OSC keeps its original semantics (any received sample).
        let fresh = |s: &VrPoseSample| {
            self.config.vr_source != VrSource::Steamvr
                || (0.0..=1.0).contains(&now.secs_since(s.received_at))
        };
        if !self.vr.iter().flatten().any(fresh) {
            Some("vr_not_available")
        } else if self.source_recalibration_required
            || (self.vr_world()
                && self.space_status.as_ref().is_some_and(|s| {
                    s.monitor.state == vr_space::MonitorState::RecalibrationRequired
                }))
        {
            Some("recalibration_required")
        } else if self.vr_world() && self.floor_y.is_none() {
            Some("floor_required")
        } else if self.vr_world() && !aligned {
            Some("vr_space_confirmation_required")
        } else if !aligned {
            Some("alignment_required")
        } else if !observations {
            Some(steamvr::OBSERVATIONS_UNAVAILABLE)
        } else {
            None
        }
    }
    fn osc_gate(
        &self,
        running: bool,
        target_available: bool,
        shared: Option<&'static str>,
    ) -> Option<&'static str> {
        if !running {
            Some("emergency_stop")
        } else if self.config.vr_source == VrSource::Steamvr {
            Some("steamvr_mode")
        } else if self.config.demo {
            Some("demo")
        } else if !self.osc_enabled {
            Some("disabled")
        } else if let Some(reason) = shared.filter(|r| *r != steamvr::OBSERVATIONS_UNAVAILABLE) {
            Some(reason)
        } else if !target_available {
            Some("target_required")
        } else if shared.is_some() {
            Some("observations_or_send_unavailable")
        } else {
            None
        }
    }
    #[cfg(test)]
    fn osc_disabled_reason(
        &self,
        enabled: bool,
        target_available: bool,
        sending: bool,
    ) -> Option<&'static str> {
        self.osc_gate(
            enabled,
            target_available,
            self.vr_output_gate(
                HostClock::now(),
                self.alignment_transform().is_some(),
                sending,
            ),
        )
    }
    fn body_busy(&self) -> bool {
        self.body_session.as_ref().is_some_and(|s| s.is_pending())
    }
    fn body_world(&self) -> bool {
        self.installed.iter().any(|k| {
            self.profiles
                .get(k)
                .is_some_and(|p| p.world == CalibrationWorld::BodyFloor)
        })
    }
    fn vr_world(&self) -> bool {
        self.installed.iter().any(|k| {
            self.profiles
                .get(k)
                .is_some_and(|p| p.world == CalibrationWorld::Vr)
        })
    }
    fn require_board_world(&self) -> Result<()> {
        if self.vr_world() {
            Err(Error::Invalid(
                "VR校正済みです。ボードの整列は別の世界として開始してください",
            ))
        } else {
            Ok(())
        }
    }
    fn check_world(&self, p: &CalibrationProfile, exclude: Option<CameraKey>) -> Result<()> {
        for k in &self.installed {
            if Some(*k) == exclude {
                continue;
            }
            if let Some(other) = self.profiles.get(k) {
                if other.world != p.world {
                    return Err(Error::Invalid(
                        "異なる基準世界のカメラは同時に使用できません",
                    ));
                }
                if p.world == CalibrationWorld::BodyFloor
                    && p.body_anchored
                        .as_ref()
                        .zip(other.body_anchored.as_ref())
                        .is_none_or(|(a, b)| a.space_id != b.space_id || a.height_m != b.height_m)
                {
                    return Err(Error::Invalid("別の身体校正のカメラは混在できません"));
                }
                if p.world == CalibrationWorld::Vr
                    && p.vr_anchored
                        .as_ref()
                        .zip(other.vr_anchored.as_ref())
                        .is_none_or(|(a, b)| a.space_id != b.space_id || a.offsets_m != b.offsets_m)
                {
                    return Err(Error::Invalid(
                        "別のVR空間で校正されています。全カメラをまとめて再校正してください",
                    ));
                }
            }
        }
        Ok(())
    }
    fn cancel_vr_for(&mut self, key: CameraKey) {
        if let Some(s) = &self.body_session
            && s.bindings.contains_key(&key)
            && self.body_busy()
        {
            s.abort("camera_changed");
        }
        if let Some(s) = &self.vr_session
            && s.bindings.contains_key(&key)
            && matches!(
                s.status()["phase"].as_str(),
                Some("collecting" | "solving" | "review")
            )
        {
            s.cancel();
            s.fail("camera_changed");
        }
    }
    fn update_space(&mut self, now: HostTime) {
        if !self.vr_world()
            || self
                .space_tick
                .is_some_and(|t| now.secs_since(t) < 0.1 - 1e-9)
        {
            return;
        }
        self.space_tick = Some(now);
        let Some(offsets) = self.installed.iter().find_map(|k| {
            self.profiles
                .get(k)?
                .vr_anchored
                .as_ref()
                .map(|v| v.offsets_m)
        }) else {
            return;
        };
        let status = self.space.update(now, offsets);
        if status.floor.state == vr_space::FloorState::Ready
            && let Some(y) = status.floor.height_m
            && self.floor_y != Some(y)
        {
            self.floor_y = Some(y);
            self.fusion = BodyFusion::new(FusionConfig {
                floor_y: y,
                ..Default::default()
            });
            for key in &self.installed {
                if let (Some(p), Some(c)) = (self.profiles.get(key), self.cameras.get(key)) {
                    self.fusion.set_camera_epoch(
                        *key,
                        CameraModel {
                            intrinsics: p.intrinsics,
                            extrinsics: p.extrinsics,
                        },
                        1.0,
                        c.epoch,
                    );
                }
            }
        }
        self.space_status = Some(status);
    }
    fn geometry_updates(&mut self) {
        for _ in 0..64 {
            let Some(result) = self.geometry.as_ref().and_then(|g| g.rx.try_recv().ok()) else {
                break;
            };
            match result {
                calib::GeometryResult::Monitor(key, generation, update) => {
                    if self.monitor_generations.get(&key) != Some(&generation) {
                        continue;
                    }
                    self.monitors.insert(key, update);
                    if update.status == MonitorStatus::GeometryChanged {
                        self.invalidate(key, HostClock::now());
                        let _ = self
                            .registry
                            .apply(key, Event::UserSuspend, HostClock::now());
                    }
                }
                calib::GeometryResult::Joints(time, joints) => {
                    if let Some(c) = &mut self.auto_collecting {
                        c.camera(time, &joints);
                    }
                }
            }
        }
    }
}
impl Drop for Engine {
    fn drop(&mut self) {
        if let Some(s) = &self.body_session {
            s.cancel();
        }
        if let Some(s) = &self.vr_session {
            s.cancel();
        }
        self.stop.store(true, Ordering::Release);
        for s in self.sessions.values() {
            s.cancel();
        }
    }
}
fn rms(values: &[f64]) -> f64 {
    (values.iter().map(|v| v * v).sum::<f64>() / values.len().max(1) as f64).sqrt()
}
pub(crate) fn fit_alignment(c: Collection) -> Result<AlignmentReport> {
    let mut fit = Vec::new();
    let mut validation = Vec::new();
    for (i, p) in c.input.points.iter().enumerate() {
        let point = ContactPoint {
            id: i as u32,
            world_point: mocap_calibration::session::board_point_to_world(Point3::from(
                Vec3::from(p.board_xyz_m),
            )),
            controller_samples: c.samples.get(&p.id).cloned().unwrap_or_default(),
        };
        if c.input.validation_point_ids.contains(&p.id) {
            validation.push(point)
        } else {
            fit.push(point)
        }
    }
    // The fixed API has no offset uncertainty field; zero is an unverified assumption.
    let report = vr_alignment::align_to_vr(
        &fit,
        &validation,
        ControllerTip {
            offset_m: Vec3::from(c.input.tip_offset_m),
            offset_uncertainty_m: 0.0,
        },
        Default::default(),
    )
    .map_err(|_| Error::Invalid("整列標本の数または幾何が不足しています"))?;
    if !report.passed {
        return Err(Error::Invalid("整列の検証誤差が上限を超えています"));
    }
    Ok(report)
}
pub(crate) fn vr_index(device: VrDevice) -> usize {
    match device {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}
pub(crate) fn transform_pose(t: RigidTransform, p: Pose3) -> Pose3 {
    Pose3 {
        position: t.rotation * p.position + t.translation,
        rotation: t.rotation * p.rotation,
    }
}

pub(crate) fn start(
    config: Config,
    mut sink: OscTrackerSink,
    target: OscTarget,
    steamvr: steamvr::Output,
) -> Result<(Control, std::thread::JoinHandle<()>)> {
    let (commands, rx) = mpsc::sync_channel(32);
    let (input, frames) = mpsc::sync_channel(128);
    let control = Control {
        preview_requested: Arc::new(AtomicU64::new(0)),
        preview: Arc::new(RwLock::new(None)),
        commands,
        input,
        output: Arc::new(AtomicBool::new(true)),
        stop: Arc::new(AtomicBool::new(false)),
        ticks: Arc::new(AtomicU64::new(0)),
        snapshots: Arc::new(RwLock::new((json!({}), json!({})))),
        device_tx: Default::default(),
    };
    let worker = control.clone();
    let thread = std::thread::Builder::new()
        .name("fusion-output".into())
        .spawn(move || {
            let period = Duration::from_secs_f64(1.0 / config.output_rate_hz as f64);
            let mut next = Instant::now();
            let mut engine = Engine::new(config);
            engine.steamvr = Some(steamvr);
            while !worker.stop.load(Ordering::Acquire) {
                // Strict budgets prevent an ingest flood from starving the output tick.
                for _ in 0..8 {
                    let Ok(request) = rx.try_recv() else { break };
                    let result = engine.apply(request.action);
                    if let Some(reply) = request.reply {
                        let _ = reply.send(result);
                    }
                }
                for _ in 0..64 {
                    let Ok(frame) = frames.try_recv() else { break };
                    engine.input(frame);
                }
                engine.step(&worker, &mut sink, &target);
                next += period;
                let now = Instant::now();
                if next < now {
                    next = now + period;
                }
                std::thread::sleep(next.saturating_duration_since(now));
            }
            if let Some(steamvr) = &mut engine.steamvr {
                steamvr.invalidate(HostClock::now());
            }
        })?;
    Ok((control, thread))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_synthetic_input::{
        motion::Motion,
        observe::Observer,
        rig::{self, Resolution},
        skeleton::Skeleton,
    };

    #[test]
    fn participation_ramp_keeps_observation_confidence() {
        let camera = rig::ring(2, 3.0, 1.3, 1.75, Resolution::Hd720)
            .unwrap()
            .remove(0);
        let key = camera.key;
        let mut engine = Engine::new(Config {
            camera_configurations: vec![crate::tests::configuration(&camera)],
            ..Default::default()
        });
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                true,
            ))
            .unwrap();
        engine
            .apply(Action::Import(
                key,
                Box::new(crate::tests::profile(&camera)),
            ))
            .unwrap();
        let at = HostTime(HostClock::now().0 + 1_000_000);
        let weight = engine.registry.weight(key, at);
        assert!(weight > 0.0 && weight < 0.1);
        let truth = Motion::Stand.sample(&Skeleton::default(), at.as_secs_f64());
        let mut observation = Observer::new(0).observe(&camera, &truth, 1).observation;
        observation.frame_time = at;
        observation.received_at = at;
        engine.input(Input::Observation(observation));
        engine.fusion.step(at);
        let stats = engine.fusion.camera_stats(key).unwrap();
        assert_eq!(stats.accepted_frames, 1);
        assert_eq!(stats.score_rejections, 0);
        assert!(stats.contributed_views > 0);
    }

    #[test]
    fn calibration_suspend_geometry_and_clock_gates_require_revalidation() {
        let camera = rig::ring(2, 3.0, 1.3, 1.75, Resolution::Hd720)
            .unwrap()
            .remove(0);
        let key = camera.key;
        let profile = crate::tests::profile(&camera);
        let config = Config {
            camera_configurations: vec![crate::tests::configuration(&camera)],
            ..Default::default()
        };
        let mut engine = Engine::new(config);
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                false,
            ))
            .unwrap();
        engine
            .apply(Action::Import(key, Box::new(profile.clone())))
            .unwrap();
        assert!(!engine.installed.contains(&key));
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                true,
            ))
            .unwrap();
        assert!(engine.installed.contains(&key));
        engine.apply(Action::Suspend(key)).unwrap();
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                true,
            ))
            .unwrap();
        assert_eq!(engine.registry.get(key).unwrap().state(), State::Suspended);
        assert!(!engine.installed.contains(&key));
        engine.apply(Action::Resume(key)).unwrap();
        assert!(engine.installed.contains(&key));
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                false,
            ))
            .unwrap();
        assert!(!engine.installed.contains(&key));
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(42),
                true,
            ))
            .unwrap();
        assert!(engine.installed.contains(&key));
        let truth = Motion::Stand.sample(&Skeleton::default(), HostClock::now().as_secs_f64());
        let mut bad = Observer::new(0).observe(&camera, &truth, 1).observation;
        bad.image_size.width += 1;
        engine.input(Input::Observation(bad));
        assert!(!engine.installed.contains(&key));
        assert_eq!(
            engine.registry.get(key).unwrap().state(),
            State::Recalibrating
        );
        engine
            .apply(Action::Import(key, Box::new(profile)))
            .unwrap();
        assert!(engine.installed.contains(&key));
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(2),
                ClockId(42),
                true,
            ))
            .unwrap();
        assert!(!engine.installed.contains(&key));
        assert_eq!(
            engine.registry.get(key).unwrap().state(),
            State::Recalibrating
        );
    }
}
