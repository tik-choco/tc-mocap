//! Bounded, corner-only calibration workers and independent geometry monitoring.
use super::CalibrationCorners;
use crate::{Config, Error, Result, device_tx::DeviceSender, usb::FrameTap};
use mocap_calibration::{
    board::Board,
    profile::{CalibrationProfile, CameraConfiguration, Crop, FocusCondition},
    session::{CalibrationSession, SessionConfig, SessionHint},
};
use mocap_core::*;
use mocap_protocol::pb::{self, envelope::Body};
use serde_json::{Value, json};
use std::sync::{
    Arc, RwLock,
    atomic::{AtomicBool, Ordering},
    mpsc,
};
use tokio::sync::oneshot;

pub(crate) fn default_board() -> Board {
    Board {
        squares_x: 7,
        squares_y: 5,
        square_size_m: 0.04,
        marker_size_m: 0.03,
        board_id: "default".into(),
    }
}
pub(crate) fn load_board(config: &Config) -> Result<Board> {
    let path = config.data_dir.join("board.json");
    let board = if path.exists() {
        serde_json::from_slice(&std::fs::read(path)?)?
    } else {
        default_board()
    };
    validate_board(&board)?;
    Ok(board)
}
pub(crate) fn board_spec(b: &Board) -> mocap_charuco::BoardSpec {
    mocap_charuco::BoardSpec {
        squares_x: b.squares_x,
        squares_y: b.squares_y,
        square_len: b.square_size_m as f32,
        marker_len: b.marker_size_m as f32,
        dictionary: mocap_charuco::Dictionary::Aruco4x4_50,
    }
}
pub(crate) fn validate_board(b: &Board) -> Result<()> {
    b.validate()
        .map_err(|_| Error::Invalid("ボード定義が不正です"))?;
    board_spec(b)
        .validate()
        .map_err(|_| Error::Invalid("ボードが辞書の容量を超えています"))
}
pub(crate) fn board_json(b: &Board) -> Value {
    json!({"board_id":b.board_id,"squares_x":b.squares_x,"squares_y":b.squares_y,"square_m":b.square_size_m,"marker_m":b.marker_size_m})
}
pub(crate) fn configuration(
    key: CameraKey,
    size: ImageSize,
    facing: &str,
    locked: bool,
) -> CameraConfiguration {
    CameraConfiguration {
        camera: key,
        lens_id: if key.device == DeviceId::LOCAL {
            format!("usb-{}", key.index)
        } else {
            format!("{facing}-{}", key.index)
        },
        resolution: size,
        crop: Crop {
            x: 0,
            y: 0,
            width: size.width,
            height: size.height,
        },
        focus: if locked {
            FocusCondition::Locked {
                setting_id: "device-lock".into(),
            }
        } else {
            FocusCondition::Auto
        },
    }
}
fn wire_board(b: &Board) -> pb::BoardSpec {
    pb::BoardSpec {
        board_id: b.board_id.clone(),
        squares_x: b.squares_x,
        squares_y: b.squares_y,
        square_m: b.square_size_m as f32,
        marker_m: b.marker_size_m as f32,
        dictionary: "DICT_4X4_50".into(),
    }
}
enum Command {
    Corners(CalibrationCorners),
    Frame(mocap_capture::Frame),
    World(oneshot::Sender<Result<Value>>),
    Finish(String, oneshot::Sender<Result<Box<CalibrationProfile>>>),
    Intrinsic(oneshot::Sender<Result<IntrinsicProfile>>),
}
/// Independently validated board intrinsics bound to exact sensor settings.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct IntrinsicProfile {
    pub configuration: CameraConfiguration,
    pub intrinsics: Intrinsics,
    pub validation: mocap_calibration::quality::ReprojectionStatistics,
}
impl IntrinsicProfile {
    pub fn valid_for(&self, c: &CameraConfiguration) -> bool {
        let scale = f64::from(c.resolution.height) / 720.0;
        self.configuration == *c
            && self.intrinsics.size == c.resolution
            && self.validation.count > 0
            && self.validation.median_px.is_finite()
            && self.validation.p95_px.is_finite()
            && self.validation.median_px >= 0.0
            && self.validation.median_px <= self.validation.p95_px
            && self.validation.median_px <= 2.0 * scale
            && self.validation.p95_px <= 5.0 * scale
    }
}
#[derive(Clone)]
pub(crate) struct Session {
    pub generation: u64,
    pub epoch: CameraEpoch,
    pub snapshot: Arc<RwLock<Value>>,
    commands: mpsc::SyncSender<Command>,
    canceled: Arc<AtomicBool>,
    key: CameraKey,
    board: Board,
    device_tx: DeviceSender,
    frame_busy: Arc<AtomicBool>,
    configuration: CameraConfiguration,
}
impl Session {
    pub fn start(
        configuration: CameraConfiguration,
        board: Board,
        epoch: CameraEpoch,
        generation: u64,
        device_tx: DeviceSender,
        stop: Arc<AtomicBool>,
    ) -> Result<Self> {
        validate_board(&board)?;
        let key = configuration.camera;
        let core = CalibrationSession::new(
            key,
            board.clone(),
            configuration.resolution,
            configuration.focus.clone(),
            SessionConfig::new(configuration.lens_id.clone(), configuration.crop),
        )
        .map_err(|_| Error::Invalid("カメラ設定が不正です"))?;
        let (commands, rx) = mpsc::sync_channel(4);
        let session = Self {
            generation,
            epoch,
            snapshot: Arc::new(RwLock::new(progress_json(&core, "intrinsics", 0, None))),
            commands,
            canceled: Arc::new(AtomicBool::new(false)),
            key,
            board,
            device_tx,
            frame_busy: Arc::new(AtomicBool::new(false)),
            configuration,
        };
        if key.device != DeviceId::LOCAL && !session.send_control(true) {
            return Err(Error::Invalid("認証済み端末に校正指示を送れません"));
        }
        let worker = session.clone();
        if let Err(e) = std::thread::Builder::new()
            .name("camera-calibration".into())
            .spawn(move || worker.run(core, rx, stop))
        {
            session.cancel();
            return Err(e.into());
        }
        Ok(session)
    }
    fn send_control(&self, enabled: bool) -> bool {
        self.device_tx.send(
            self.key.device,
            Body::CalibrationControl(pb::CalibrationControl {
                camera_index: self.key.index,
                camera_epoch: self.epoch.0,
                enabled,
                board: Some(wire_board(&self.board)),
                max_rate_hz: 4.0,
            }),
        )
    }
    pub fn cancel(&self) {
        self.canceled.store(true, Ordering::Release);
        if self.key.device != DeviceId::LOCAL {
            self.send_control(false);
        }
    }
    pub fn is_canceled(&self) -> bool {
        self.canceled.load(Ordering::Acquire)
    }
    pub fn corners(&self, c: CalibrationCorners) {
        if c.key == self.key && c.board_id == self.board.board_id && c.corners.len() <= 256 {
            let _ = self.commands.try_send(Command::Corners(c));
        }
    }
    pub fn tap(&self) -> FrameTap {
        let worker = self.clone();
        Arc::new(move |frame, _| {
            if !worker.is_canceled()
                && worker
                    .frame_busy
                    .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
                && worker
                    .commands
                    .try_send(Command::Frame(frame.clone()))
                    .is_err()
            {
                worker.frame_busy.store(false, Ordering::Release);
            }
        })
    }
    pub async fn world(&self) -> Result<Value> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .try_send(Command::World(tx))
            .map_err(|_| Error::Busy)?;
        rx.await.map_err(|_| Error::Stopped)?
    }
    pub async fn finish(&self, date: String) -> Result<Box<CalibrationProfile>> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .try_send(Command::Finish(date, tx))
            .map_err(|_| Error::Busy)?;
        rx.await.map_err(|_| Error::Stopped)?
    }
    pub async fn intrinsic(&self) -> Result<IntrinsicProfile> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .try_send(Command::Intrinsic(tx))
            .map_err(|_| Error::Busy)?;
        rx.await.map_err(|_| Error::Stopped)?
    }
    fn run(
        &self,
        mut core: CalibrationSession,
        rx: mpsc::Receiver<Command>,
        stop: Arc<AtomicBool>,
    ) {
        let mut stage = "intrinsics";
        let mut last_corners = 0;
        let mut last_detection = None;
        let mut last_feedback = None;
        while !self.is_canceled() && !stop.load(Ordering::Acquire) {
            let Ok(command) = rx.recv_timeout(std::time::Duration::from_millis(100)) else {
                continue;
            };
            let mut error = None;
            match command {
                Command::Intrinsic(reply) => {
                    if stage != "intrinsics" {
                        let _ = reply.send(Err(Error::Invalid("内部校正の収集段階ではありません")));
                        continue;
                    }
                    self.publish(&core, "fitting", last_corners, None);
                    let result = core
                        .fit_intrinsics()
                        .map_err(|_| {
                            Error::Invalid("内部校正の観測数・被覆・姿勢または品質が不足しています")
                        })
                        .and_then(|r| {
                            Ok(IntrinsicProfile {
                                configuration: self.configuration.clone(),
                                intrinsics: r.intrinsics,
                                validation: r
                                    .validation_reprojection
                                    .ok_or(Error::Invalid("独立した内部校正の検証が必要です"))?,
                            })
                        });
                    stage = if result.is_ok() { "done" } else { "intrinsics" };
                    let _ = reply.send(result);
                }
                Command::World(reply) => {
                    if stage != "intrinsics" {
                        let _ = reply.send(Err(Error::Invalid("内部校正の収集段階ではありません")));
                        continue;
                    }
                    stage = "fitting";
                    self.publish(&core, stage, last_corners, None);
                    let result = core
                        .fit_intrinsics()
                        .and_then(|_| core.begin_world_capture())
                        .map_err(|_| {
                            Error::Invalid("内部校正の観測数・被覆・姿勢または品質が不足しています")
                        });
                    stage = if result.is_ok() {
                        "world"
                    } else {
                        "intrinsics"
                    };
                    if result.is_err() {
                        error = Some("intrinsics_failed");
                    }
                    let _ = reply.send(result.map(|_| json!({"ok":true})));
                }
                Command::Finish(date, reply) => {
                    if stage != "world" {
                        let _ =
                            reply.send(Err(Error::Invalid("床ボードの収集段階へ進んでください")));
                        continue;
                    }
                    self.publish(&core, "fitting", last_corners, None);
                    let result = core
                        .finish(date)
                        .map(Box::new)
                        .map_err(|_| Error::Invalid("床ボード観測または校正品質が不足しています"));
                    stage = if result.is_ok() { "done" } else { "world" };
                    if result.is_err() {
                        error = Some("quality_failed");
                    }
                    self.publish(&core, stage, last_corners, error);
                    let _ = reply.send(result);
                    continue;
                }
                Command::Frame(frame) => {
                    if last_detection.is_some_and(|t| frame.timestamp.secs_since(t) < 0.125) {
                        self.frame_busy.store(false, Ordering::Release);
                        continue;
                    }
                    last_detection = Some(frame.timestamp);
                    let result = detect_frame(&frame, &self.board);
                    let Ok(corners) = result else {
                        self.frame_busy.store(false, Ordering::Release);
                        self.publish(&core, stage, 0, Some("frame_format_or_detection"));
                        continue;
                    };
                    last_corners = corners.len();
                    if stage == "intrinsics" {
                        core.push_view(frame.timestamp, &corners);
                    } else if stage == "world" {
                        core.push_world_view(frame.timestamp, &corners);
                    }
                    self.frame_busy.store(false, Ordering::Release);
                }
                Command::Corners(c) => {
                    if c.board_id != self.board.board_id {
                        continue;
                    }
                    last_corners = c.corners.len();
                    if stage == "intrinsics" {
                        core.push_view(c.time, &c.corners);
                    } else if stage == "world" {
                        core.push_world_view(c.time, &c.corners);
                    }
                }
            }
            self.publish(&core, stage, last_corners, error);
            let now = HostClock::now();
            if self.key.device != DeviceId::LOCAL
                && last_feedback.is_none_or(|t| now.secs_since(t) >= 0.5)
            {
                let p = core.progress();
                last_feedback = Some(now);
                self.device_tx.send(
                    self.key.device,
                    Body::CalibrationFeedback(pb::CalibrationFeedback {
                        camera_index: self.key.index,
                        stage: stage.into(),
                        coverage: p.coverage_fraction as f32,
                        fit_views: p.kept_fit_views as u32,
                        validation_views: p.kept_validation_views as u32,
                        hint: hint(&core, stage, last_corners).into(),
                        last_corners: last_corners as u32,
                    }),
                );
            }
        }
        if self.key.device != DeviceId::LOCAL {
            self.send_control(false);
        }
    }
    fn publish(&self, core: &CalibrationSession, stage: &str, last: usize, error: Option<&str>) {
        if let Ok(mut s) = self.snapshot.write() {
            *s = progress_json(core, stage, last, error);
        }
    }
}
fn hint(core: &CalibrationSession, stage: &str, last: usize) -> &'static str {
    if last == 0 {
        return "NoBoard";
    }
    if stage == "world" {
        return if core.progress().world_stills == 0 {
            "PlaceOnFloor"
        } else if core.progress().world_stills < 4 || core.progress().world_time_span_s < 1.0 {
            "HoldStill"
        } else {
            "Ready"
        };
    }
    match core.progress().hint {
        SessionHint::MoveToUncoveredArea { .. } => "MoveToUncoveredArea",
        SessionHint::TiltMore => "TiltMore",
        SessionHint::MoveCloser => "MoveCloser",
        SessionHint::MoveFarther => "MoveFarther",
        SessionHint::HoldStill => "HoldStill",
        SessionHint::Ready => "Ready",
    }
}
fn progress_json(
    core: &CalibrationSession,
    stage: &str,
    last: usize,
    error: Option<&str>,
) -> Value {
    let p = core.progress();
    json!({"stage":stage,"fit_views":p.kept_fit_views,"validation_views":p.kept_validation_views,"coverage":p.coverage_fraction,"coverage_grid":{"cols":p.grid_columns,"rows":p.grid_rows,"cells":p.grid_occupancy},"tilt_spread_deg":p.tilt_spread_degrees,"hint":hint(core,stage,last),"last_corners":last,"world_views":p.world_stills,"ready":if stage=="world"{p.world_stills>=4 && p.world_time_span_s>=1.0}else{p.ready_for_intrinsics},"error":error})
}
fn detect_frame(frame: &mocap_capture::Frame, board: &Board) -> Result<Vec<(u32, f64, f64)>> {
    use mocap_capture::PixelFormat;
    use mocap_charuco::GrayImage;
    let (w, h, s) = (
        frame.size.width as usize,
        frame.size.height as usize,
        frame.stride as usize,
    );
    let mut gray = Vec::new();
    if matches!(frame.format, PixelFormat::Bgra8 | PixelFormat::Rgb8) {
        let channels = if frame.format == PixelFormat::Bgra8 {
            4
        } else {
            3
        };
        if w == 0
            || h == 0
            || w > 8192
            || h > 8192
            || w.saturating_mul(h) > 16_777_216
            || s < w * channels
            || frame.data.len() < (h - 1).saturating_mul(s).saturating_add(w * channels)
        {
            return Err(Error::Invalid("画像形式が不正です"));
        }
        gray.reserve(w * h);
        for row in 0..h {
            for col in 0..w {
                let pixel = &frame.data[row * s + col * channels..][..channels];
                let (r, g, b) = if channels == 4 {
                    (pixel[2], pixel[1], pixel[0])
                } else {
                    (pixel[0], pixel[1], pixel[2])
                };
                gray.push(
                    ((77 * u32::from(r) + 150 * u32::from(g) + 29 * u32::from(b)) >> 8) as u8,
                );
            }
        }
    }
    let image = match frame.format {
        PixelFormat::Nv12 => GrayImage::from_nv12(w, h, s, &frame.data),
        PixelFormat::Yuy2 => GrayImage::from_yuy2(w, h, s, &frame.data),
        PixelFormat::Bgra8 | PixelFormat::Rgb8 => GrayImage::new(w, h, w, &gray),
        _ => return Err(Error::Invalid("圧縮画像は校正検出に使用できません")),
    }
    .map_err(|_| Error::Invalid("画像形式が不正です"))?;
    mocap_charuco::detect(image, &board_spec(board), &Default::default())
        .map(|d| {
            d.corners
                .into_iter()
                .map(|c| (c.id, f64::from(c.u), f64::from(c.v)))
                .collect()
        })
        .map_err(|_| Error::Invalid("ボード検出に失敗しました"))
}
pub(crate) fn persist(config: &Config, profile: &CalibrationProfile) -> Result<()> {
    let dir = config.data_dir.join("calibration");
    std::fs::create_dir_all(&dir)?;
    let key = profile.configuration.camera;
    let target = dir.join(format!("{}-{}.json", key.device.0, key.index));
    let temporary = target.with_extension("json.tmp");
    std::fs::write(
        &temporary,
        profile
            .to_json()
            .map_err(|_| Error::Invalid("校正品質が不足しています"))?,
    )?;
    std::fs::rename(temporary, target)?;
    Ok(())
}
/// UTC creation date derived from the system clock (Gregorian calendar).
pub(crate) fn utc_date() -> Result<String> {
    let seconds = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_err(|_| Error::Invalid("システム時計が不正です"))?
        .as_secs();
    if seconds > 253_402_300_799 {
        return Err(Error::Invalid("システム時計が不正です"));
    }
    let z = (seconds / 86_400) as i64 + 719_468;
    let era = z / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let mut year = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = mp + if mp < 10 { 3 } else { -9 };
    year += i64::from(month <= 2);
    let hour = seconds / 3600 % 24;
    let minute = seconds / 60 % 60;
    let second = seconds % 60;
    Ok(format!(
        "{year:04}-{month:02}-{day:02}T{hour:02}:{minute:02}:{second:02}Z"
    ))
}

use mocap_body_fusion::{BufferConfig, JointEstimate2D, ObservationBuffer};
use mocap_calibration::monitor::{
    IndependentSkeleton, MonitorConfig, MonitorStatus, MonitorUpdate, RecalibrationMonitor,
};
use std::collections::BTreeMap;

pub(crate) enum GeometryCommand {
    Install(CameraKey, Box<CalibrationProfile>, u64),
    Remove(CameraKey),
    Observation(Pose2DObservation),
    Tick(HostTime, bool),
}
pub(crate) enum GeometryResult {
    Monitor(CameraKey, u64, MonitorUpdate),
    Joints(HostTime, Vec<(Joint, Point3, f32)>),
}
struct Monitored {
    model: CameraModel,
    epoch: Option<CameraEpoch>,
    generation: u64,
    buffer: ObservationBuffer,
    monitor: RecalibrationMonitor,
    last_monitor: Option<HostTime>,
    changed: bool,
    last_update: Option<MonitorUpdate>,
}
pub(crate) struct GeometryWorker {
    pub tx: mpsc::SyncSender<GeometryCommand>,
    pub rx: mpsc::Receiver<GeometryResult>,
}
impl GeometryWorker {
    pub fn start(stop: Arc<AtomicBool>) -> Result<Self> {
        let (tx, commands) = mpsc::sync_channel(128);
        let (results, rx) = mpsc::sync_channel(64);
        std::thread::Builder::new()
            .name("independent-geometry".into())
            .spawn(move || {
                let mut cameras: BTreeMap<CameraKey, Monitored> = BTreeMap::new();
                while !stop.load(Ordering::Acquire) {
                    let command = match commands.recv_timeout(std::time::Duration::from_millis(100))
                    {
                        Ok(c) => c,
                        Err(mpsc::RecvTimeoutError::Disconnected) => break,
                        Err(_) => continue,
                    };
                    match command {
                        GeometryCommand::Install(key, p, generation) => {
                            if let Ok(monitor) = RecalibrationMonitor::new(
                                key,
                                MonitorConfig::for_focus(&p.configuration.focus),
                            ) {
                                cameras.insert(
                                    key,
                                    Monitored {
                                        model: CameraModel {
                                            intrinsics: p.intrinsics,
                                            extrinsics: p.extrinsics,
                                        },
                                        epoch: None,
                                        generation,
                                        buffer: ObservationBuffer::new(BufferConfig {
                                            max_frames: 24,
                                            nearest_limit_s: 0.025,
                                            ..Default::default()
                                        }),
                                        monitor,
                                        last_monitor: None,
                                        changed: false,
                                        last_update: None,
                                    },
                                );
                            }
                        }
                        GeometryCommand::Remove(key) => {
                            cameras.remove(&key);
                        }
                        GeometryCommand::Observation(obs) => {
                            let key = obs.camera;
                            let time = obs.frame_time;
                            let Some(c) = cameras.get_mut(&key) else {
                                continue;
                            };
                            if c.changed
                                || c.epoch.is_some_and(|e| e != obs.epoch)
                                || c.model.intrinsics.size != obs.image_size
                                || c.model.intrinsics.revision != obs.intrinsics_revision
                            {
                                continue;
                            }
                            c.epoch = Some(obs.epoch);
                            if !c.buffer.push(obs)
                                || c.last_monitor
                                    .is_some_and(|last| time.secs_since(last) < 0.2)
                            {
                                continue;
                            }
                            c.last_monitor = Some(time);
                            let reference = independent_reference(&cameras, key, time);
                            let Some(c) = cameras.get_mut(&key) else {
                                continue;
                            };
                            if let Some(reference) = reference
                                && let Ok(update) = c.monitor.observe(&c.model, &reference)
                            {
                                c.changed = update.status == MonitorStatus::GeometryChanged;
                                c.last_update = Some(update);
                                let _ = results.try_send(GeometryResult::Monitor(
                                    key,
                                    c.generation,
                                    update,
                                ));
                            }
                        }
                        GeometryCommand::Tick(time, auto) => {
                            for (key, c) in &cameras {
                                if c.changed
                                    && let Some(update) = c.last_update
                                {
                                    let _ = results.try_send(GeometryResult::Monitor(
                                        *key,
                                        c.generation,
                                        update,
                                    ));
                                }
                            }
                            if !auto {
                                continue;
                            }
                            let joints = Joint::ALL
                                .into_iter()
                                .filter_map(|joint| {
                                    let views = joint_views(&cameras, None, time, joint);
                                    triangulate(&views)
                                        .map(|(point, score, _)| (joint, point, score as f32))
                                })
                                .collect();
                            let _ = results.try_send(GeometryResult::Joints(time, joints));
                        }
                    }
                }
            })?;
        Ok(Self { tx, rx })
    }
}
type View = (CameraKey, CameraModel, JointEstimate2D);
fn joint_views(
    cameras: &BTreeMap<CameraKey, Monitored>,
    exclude: Option<CameraKey>,
    time: HostTime,
    joint: Joint,
) -> Vec<View> {
    let mut views: Vec<_> = cameras
        .iter()
        .filter(|(key, c)| Some(**key) != exclude && !c.changed)
        .filter_map(|(key, c)| {
            c.buffer
                .estimate(time, joint, 2.0)
                .filter(|e| {
                    e.score >= 0.65
                        && e.time_uncertainty_s <= 0.025
                        && time.secs_since(e.observation_time).abs() <= 0.025
                })
                .map(|e| (*key, c.model, e))
        })
        .collect();
    views.sort_by(|a, b| b.2.score.total_cmp(&a.2.score));
    views.truncate(4);
    views
}
fn independent_reference(
    cameras: &BTreeMap<CameraKey, Monitored>,
    key: CameraKey,
    time: HostTime,
) -> Option<IndependentSkeleton> {
    let camera = cameras.get(&key)?;
    let mut r = IndependentSkeleton {
        contributing_cameras: Vec::new(),
        world_points: Vec::new(),
        image_points: Vec::new(),
    };
    for joint in Joint::ALL {
        let Some(pixel) = camera
            .buffer
            .estimate(time, joint, 2.0)
            .filter(|e| e.score >= 0.65 && e.time_uncertainty_s <= 0.025)
        else {
            continue;
        };
        if let Some((point, _, contributors)) =
            triangulate(&joint_views(cameras, Some(key), time, joint))
        {
            r.world_points.push(point);
            r.image_points.push(pixel.pixel);
            for k in contributors {
                if !r.contributing_cameras.contains(&k) {
                    r.contributing_cameras.push(k);
                }
            }
        }
    }
    (r.world_points.len() >= 3 && r.contributing_cameras.len() >= 2).then_some(r)
}
fn ray_fit(views: &[View]) -> Option<Point3> {
    if views.len() < 2 {
        return None;
    }
    let mut normal = Mat3::zeros();
    let mut rhs = Vec3::zeros();
    let mut spread: f64 = 0.0;
    for (_, model, e) in views {
        let ray = model.pixel_ray_world(e.pixel.x, e.pixel.y);
        for (_, other, pixel) in views {
            spread = spread.max(
                ray.cross(&other.pixel_ray_world(pixel.pixel.x, pixel.pixel.y))
                    .norm(),
            );
        }
        let projection = (Mat3::identity() - ray * ray.transpose()) * e.score;
        normal += projection;
        rhs += projection * model.extrinsics.center().coords;
    }
    if spread < 5_f64.to_radians().sin() {
        return None;
    }
    let p = Point3::from(normal.lu().solve(&rhs)?);
    (p.coords.iter().all(|v| v.is_finite() && v.abs() <= 100.0)
        && views.iter().all(|(_, m, _)| m.project(&p).is_some()))
    .then_some(p)
}
fn triangulate(views: &[View]) -> Option<(Point3, f64, Vec<CameraKey>)> {
    let mut best = Vec::new();
    for a in 0..views.len() {
        for b in a + 1..views.len() {
            let Some(point) = ray_fit(&[views[a], views[b]]) else {
                continue;
            };
            let consensus: Vec<_> = views
                .iter()
                .copied()
                .filter(|(_, m, e)| {
                    m.project(&point).is_some_and(|p| {
                        (p - e.pixel).norm() * 720.0 / f64::from(m.intrinsics.size.height) <= 5.0
                    })
                })
                .collect();
            if consensus.len() > best.len() {
                best = consensus;
            }
        }
    }
    let p = ray_fit(&best)?;
    if best.iter().any(|(_, m, e)| {
        m.project(&p).is_none_or(|pixel| {
            (pixel - e.pixel).norm() * 720.0 / f64::from(m.intrinsics.size.height) > 5.0
        })
    }) {
        return None;
    }
    Some((
        p,
        best.iter().map(|v| v.2.score).fold(1.0, f64::min),
        best.iter().map(|v| v.0).collect(),
    ))
}

#[cfg(test)]
mod tests {
    use super::super::{Action, Engine};
    use super::*;
    use mocap_camera_registry::State;
    use std::sync::Mutex;
    fn intrinsic() -> Intrinsics {
        Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 900.0,
            fy: 910.0,
            cx: 637.0,
            cy: 357.0,
            distortion: Distortion {
                k1: -0.12,
                k2: 0.035,
                p1: 0.001,
                p2: -0.0008,
                k3: 0.0,
            },
            revision: 1,
        }
    }
    fn test_board() -> Board {
        Board {
            squares_x: 9,
            squares_y: 7,
            square_size_m: 0.065,
            marker_size_m: 0.045,
            board_id: "floor-board".into(),
        }
    }
    fn projected(board: &Board, pose: Extrinsics, n: usize) -> Vec<(u32, f64, f64)> {
        let model = CameraModel {
            intrinsics: intrinsic(),
            extrinsics: pose,
        };
        board
            .corners()
            .unwrap()
            .into_iter()
            .map(|c| {
                let pixel = model.project(&c.position).unwrap();
                let phase = (c.id as usize * 17 + n * 31) as f64;
                (
                    c.id,
                    pixel.x + phase.sin() * 0.12,
                    pixel.y + (phase * 1.73).cos() * 0.12,
                )
            })
            .collect()
    }
    fn send_corners(s: &Session, time: f64, corners: Vec<(u32, f64, f64)>) {
        s.commands
            .send(Command::Corners(CalibrationCorners {
                key: s.key,
                time: HostTime::from_secs_f64(time),
                board_id: s.board.board_id.clone(),
                corners,
            }))
            .unwrap();
    }
    #[tokio::test]
    async fn phone_session_fits_persists_activates_and_cancel_restores_profile() {
        let key = CameraKey {
            device: DeviceId(17),
            index: 0,
        };
        let board = test_board();
        let config = Config {
            data_dir: std::env::temp_dir()
                .join(format!("mocap-calib-worker-{}", std::process::id())),
            ..Default::default()
        };
        let mut engine = Engine::new(config.clone());
        engine
            .apply(Action::CameraConfiguration(configuration(
                key,
                intrinsic().size,
                "environment",
                false,
            )))
            .unwrap();
        engine
            .apply(Action::CameraReady(
                key,
                SessionId(1),
                CameraEpoch(1),
                ClockId(2),
                true,
            ))
            .unwrap();
        let messages = Arc::new(Mutex::new(Vec::new()));
        let captured = messages.clone();
        let sender = DeviceSender::default();
        sender.install(Box::new(move |device, body| {
            assert_eq!(device, DeviceId(17));
            captured.lock().unwrap().push((HostClock::now(), body));
            true
        }));
        let (tx, rx) = oneshot::channel();
        engine
            .apply(Action::StartCalibration(
                key,
                board.clone(),
                sender.clone(),
                tx,
            ))
            .unwrap();
        let s = rx.await.unwrap().unwrap();
        assert_eq!(engine.registry.get(key).unwrap().state(), State::Suspended);
        assert!(!engine.installed.contains(&key));
        for n in 0..64 {
            let a = n as f64 * 2.399;
            let r =
                Quat::from_euler_angles(a.sin() * 0.55, (a * 1.71).cos() * 0.55, a.cos() * 0.12);
            let d = 1.15 + (n % 5) as f64 * 0.15;
            let pose = Extrinsics {
                rotation: r,
                translation: Vec3::new(a.cos() * 0.4 * d, (a * 1.2).sin() * 0.21 * d, d)
                    - r * Vec3::new(0.2925, 0.2275, 0.0),
            };
            let corners = projected(&board, pose, n);
            if n == 0 {
                engine.input(super::super::Input::Calibration(CalibrationCorners {
                    key,
                    time: HostTime(0),
                    board_id: board.board_id.clone(),
                    corners,
                }));
            } else {
                send_corners(&s, n as f64 * 0.3, corners);
            }
        }
        let (tx, rx) = oneshot::channel();
        s.commands.send(Command::World(tx)).unwrap();
        rx.await.unwrap().unwrap();
        let pose = Extrinsics {
            rotation: Quat::from_euler_angles(0.5, -0.2, 0.07),
            translation: Vec3::new(-0.27, -0.2, 1.6),
        };
        for n in 0..4 {
            send_corners(&s, 30.0 + n as f64 * 0.4, projected(&board, pose, n));
        }
        let (tx, rx) = oneshot::channel();
        s.commands
            .send(Command::Finish("2026-10-07T12:00:00Z".into(), tx))
            .unwrap();
        let profile = rx.await.unwrap().unwrap();
        {
            let snapshot = s.snapshot.read().unwrap();
            let cols = snapshot["coverage_grid"]["cols"].as_u64().unwrap();
            let rows = snapshot["coverage_grid"]["rows"].as_u64().unwrap();
            assert!((1..=16).contains(&cols) && (1..=16).contains(&rows));
            assert_eq!(
                snapshot["coverage_grid"]["cells"].as_array().unwrap().len(),
                (cols * rows) as usize
            );
            assert!(
                snapshot["coverage_grid"]["cells"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .all(Value::is_boolean)
            );
            assert!(!snapshot.to_string().contains("\"corners\":"));
        }
        assert_eq!(profile.configuration.focus, FocusCondition::Auto);
        persist(&config, &profile).unwrap();
        engine
            .apply(Action::CommitCalibration(key, s.generation, profile))
            .unwrap();
        assert_eq!(engine.registry.get(key).unwrap().state(), State::Active);
        assert!(engine.installed.contains(&key));
        let restored = CalibrationProfile::from_json(
            &std::fs::read_to_string(config.data_dir.join("calibration/17-0.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(restored, engine.profiles[&key]);
        let (tx, rx) = oneshot::channel();
        engine
            .apply(Action::StartCalibration(key, board, sender, tx))
            .unwrap();
        let next = rx.await.unwrap().unwrap();
        engine.apply(Action::CancelCalibration(key)).unwrap();
        assert!(next.is_canceled());
        assert_eq!(engine.registry.get(key).unwrap().state(), State::Active);
        assert!(
            engine
                .apply(Action::CommitCalibration(
                    key,
                    s.generation,
                    Box::new(restored)
                ))
                .is_err()
        );
        let messages = messages.lock().unwrap();
        assert!(messages.iter().any(|(_,m)|matches!(m,Body::CalibrationControl(c) if c.enabled && c.max_rate_hz==4.0 && c.camera_epoch==1)));
        assert!(
            messages
                .iter()
                .any(|(_, m)| matches!(m,Body::CalibrationControl(c) if !c.enabled))
        );
        let feedback: Vec<_> = messages
            .iter()
            .filter(|(_, m)| matches!(m, Body::CalibrationFeedback(_)))
            .collect();
        assert!(!feedback.is_empty());
        for pair in feedback.windows(2) {
            assert!(pair[1].0.secs_since(pair[0].0) >= 0.5);
        }
        drop(messages);
        std::fs::remove_dir_all(&config.data_dir).unwrap();
    }
    #[test]
    fn independent_monitor_excludes_self_and_suspends_perturbed_camera() {
        use mocap_synthetic_input::{
            motion::Motion,
            observe::Observer,
            rig::{self, Resolution},
            skeleton::Skeleton,
        };
        let cameras = rig::ring(4, 3.0, 1.3, 1.75, Resolution::Hd720).unwrap();
        let config = Config {
            camera_configurations: cameras.iter().map(crate::tests::configuration).collect(),
            ..Default::default()
        };
        let mut engine = Engine::new(config);
        let bad = cameras.last().unwrap().key;
        for camera in &cameras {
            engine
                .apply(Action::CameraReady(
                    camera.key,
                    SessionId(1),
                    CameraEpoch(1),
                    ClockId(1),
                    true,
                ))
                .unwrap();
            let mut profile = crate::tests::profile(camera);
            if camera.key == bad {
                profile.extrinsics.translation.x += 0.12;
            }
            engine
                .apply(Action::Import(camera.key, Box::new(profile)))
                .unwrap();
        }
        let mut observer = Observer::new(0);
        for n in 0..20 {
            let time = 1.0 + n as f64 * 0.25;
            let truth = Motion::Stand.sample(&Skeleton::default(), time);
            for camera in &cameras {
                let obs = observer.observe(camera, &truth, n).observation;
                engine
                    .geometry
                    .as_ref()
                    .unwrap()
                    .tx
                    .send(GeometryCommand::Observation(obs))
                    .unwrap();
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
            engine.geometry_updates();
        }
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(2);
        while engine.installed.contains(&bad) && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(5));
            engine.geometry_updates();
        }
        assert!(!engine.installed.contains(&bad));
        assert!(engine.cameras[&bad].stale);
        assert_eq!(engine.registry.get(bad).unwrap().state(), State::Suspended);
        assert_eq!(engine.monitors[&bad].status, MonitorStatus::GeometryChanged);
        engine.apply(Action::Resume(bad)).unwrap();
        assert!(!engine.installed.contains(&bad));
        let mut rig = BTreeMap::new();
        for camera in cameras.iter().take(2) {
            let mut buffer = ObservationBuffer::new(Default::default());
            buffer.push(
                observer
                    .observe(
                        camera,
                        &Motion::Stand.sample(&Skeleton::default(), 10.0),
                        100,
                    )
                    .observation,
            );
            rig.insert(
                camera.key,
                Monitored {
                    model: camera.model,
                    epoch: Some(CameraEpoch(1)),
                    generation: 1,
                    buffer,
                    monitor: RecalibrationMonitor::new(camera.key, Default::default()).unwrap(),
                    last_monitor: None,
                    changed: false,
                    last_update: None,
                },
            );
        }
        assert!(
            independent_reference(&rig, cameras[0].key, HostTime::from_secs_f64(10.0)).is_none()
        );
    }
    #[test]
    fn usb_luma_and_color_formats_detect_the_same_fixture_and_reject_truncation() {
        use mocap_capture::{Frame, PixelFormat};
        let fixture = include_bytes!("../../../crates/charuco/tests/fixtures/front.pgm");
        let luma = &fixture[15..];
        let size = ImageSize {
            width: 640,
            height: 480,
        };
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let frame = Frame {
            camera: key,
            sequence: 1,
            timestamp: HostTime(1),
            timestamp_kind: TimestampKind::Driver,
            delivered_at: HostTime(1),
            size,
            format: PixelFormat::Nv12,
            stride: 640,
            data: bytes::Bytes::copy_from_slice(luma),
        };
        let expected = detect_frame(&frame, &default_board()).unwrap();
        assert!(expected.len() >= 20);
        for format in [PixelFormat::Yuy2, PixelFormat::Bgra8, PixelFormat::Rgb8] {
            let channels = match format {
                PixelFormat::Yuy2 => 2,
                PixelFormat::Bgra8 => 4,
                _ => 3,
            };
            let packed: Vec<_> = luma
                .iter()
                .flat_map(|&y| match format {
                    PixelFormat::Yuy2 => vec![y, 128],
                    PixelFormat::Bgra8 => vec![y, y, y, 255],
                    _ => vec![y, y, y],
                })
                .collect();
            let frame = Frame {
                format,
                stride: 640 * channels,
                data: bytes::Bytes::from(packed),
                ..frame.clone()
            };
            let found = detect_frame(&frame, &default_board()).unwrap();
            assert_eq!(found, expected);
            assert!(
                detect_frame(
                    &Frame {
                        data: bytes::Bytes::from_static(&[0; 4]),
                        ..frame
                    },
                    &default_board()
                )
                .is_err()
            );
        }
    }
}
