//! Bounded raw detections and VR samples, solved away from capture and OSC.
use super::{calib, vr_index};
use crate::{Config, Error, Result};
use mocap_calibration::{
    profile::{CalibrationProfile, CameraConfiguration},
    vr_anchored::{VrAnchoredCalibration, VrAnchoredConfig, VrAnchoredReport},
};
use mocap_core::*;
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    sync::{
        Arc, RwLock,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::Duration,
};
use tokio::sync::oneshot;

// 4 cameras at 60 Hz + 3 VR devices at 90 Hz = 510 commands/s.
// Four seconds of headroom also leaves room for Finish after a two-second burst.
const COLLECTION_QUEUE_CAPACITY: usize = 2048;
const PROGRESS_INTERVAL: Duration = Duration::from_millis(250);

pub(crate) struct Binding {
    pub configuration: CameraConfiguration,
    pub epoch: CameraEpoch,
    pub session: SessionId,
    pub known: Option<Intrinsics>,
}
enum Command {
    Observation(Pose2DObservation),
    Vr(VrPoseSample),
    Finish,
    Accept(oneshot::Sender<Result<Vec<CalibrationProfile>>>),
}
#[derive(Clone)]
pub(crate) struct Session {
    pub generation: u64,
    pub bindings: Arc<BTreeMap<CameraKey, Binding>>,
    pub snapshot: Arc<RwLock<Value>>,
    pub retained: Arc<BTreeMap<CameraKey, CalibrationProfile>>,
    tx: mpsc::SyncSender<Command>,
    collecting: Arc<AtomicBool>,
    failed: Arc<AtomicBool>,
    canceled: Arc<AtomicBool>,
}
impl Session {
    #[cfg(test)]
    pub fn start(
        config: Config,
        generation: u64,
        bindings: BTreeMap<CameraKey, Binding>,
        stop: Arc<AtomicBool>,
    ) -> Result<Self> {
        Self::start_in_world(config, generation, bindings, BTreeMap::new(), stop)
    }

    pub fn start_in_world(
        config: Config,
        generation: u64,
        bindings: BTreeMap<CameraKey, Binding>,
        retained: BTreeMap<CameraKey, CalibrationProfile>,
        stop: Arc<AtomicBool>,
    ) -> Result<Self> {
        if bindings.is_empty() || bindings.len() > 4 {
            return Err(Error::Invalid("1〜4台のカメラを開始してください"));
        }
        let mut solver =
            VrAnchoredCalibration::new_with_source(VrAnchoredConfig::default(), config.vr_source)
                .map_err(|_| Error::Invalid("VR校正の設定が不正です"))?;
        if let Some(anchor) = retained.values().next() {
            let metadata = anchor
                .vr_anchored
                .as_ref()
                .ok_or(Error::Invalid("VR空間の校正が必要です"))?;
            if retained.values().any(|p| {
                p.validate().is_err()
                    || p.vr_anchored.as_ref().is_none_or(|v| {
                        v.vr_source != config.vr_source
                            || v.space_id != metadata.space_id
                            || v.offsets_m != metadata.offsets_m
                    })
            }) || bindings.keys().any(|k| retained.contains_key(k))
                || bindings.len() + retained.len() > 4
            {
                return Err(Error::Invalid("既存のVR校正が変更されています"));
            }
            solver
                .set_fixed_offsets(metadata.offsets_m)
                .map_err(|_| Error::Invalid("VR校正の共有オフセットが不正です"))?;
        }
        for (key, b) in &bindings {
            let size = b.configuration.resolution;
            solver
                .add_camera(*key, size.width, size.height, b.known)
                .map_err(|_| Error::Invalid("カメラ設定を確認してください"))?;
        }
        let (tx, rx) = mpsc::sync_channel(COLLECTION_QUEUE_CAPACITY);
        let s = Self {
            generation,
            bindings: Arc::new(bindings),
            retained: Arc::new(retained),
            snapshot: Arc::new(RwLock::new(
                json!({"phase":"collecting","error":null,"progress":[],"result":null}),
            )),
            tx,
            collecting: Arc::new(AtomicBool::new(true)),
            failed: Arc::new(AtomicBool::new(false)),
            canceled: Arc::new(AtomicBool::new(false)),
        };
        let worker = s.clone();
        std::thread::Builder::new()
            .name("vr-calibration".into())
            .spawn(move || {
                let mut report: Option<VrAnchoredReport> = None;
                let mut last_vr = [None; 3];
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
                            let points: Vec<_> = o
                                .joints
                                .iter()
                                .map(|j| (j.joint, f64::from(j.u), f64::from(j.v), j.score))
                                .collect();
                            solver.push_keypoints(o.camera, o.frame_time, &points)
                        }
                        Command::Vr(v)
                            if report.is_none() && !worker.failed.load(Ordering::Acquire) =>
                        {
                            let i = vr_index(v.device);
                            if last_vr[i].is_some_and(|t| t >= v.received_at) {
                                continue;
                            }
                            last_vr[i] = Some(v.received_at);
                            solver.push_vr(&v)
                        }
                        Command::Finish => {
                            if worker.failed.load(Ordering::Acquire) {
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
                                            json!(if r.passed { "review" } else { "failed" });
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
                                    return Err(Error::Invalid("VR校正をやり直してください"));
                                }
                                let r = report.as_ref().filter(|r| r.passed).ok_or(
                                    Error::Invalid("品質条件を満たす校正結果がありません"),
                                )?;
                                let date = calib::utc_date()?;
                                let space_id = if let Some(anchor) = worker.retained.values().next()
                                {
                                    anchor
                                        .vr_anchored
                                        .as_ref()
                                        .ok_or(Error::Invalid("VR空間の校正が必要です"))?
                                        .space_id
                                        .clone()
                                } else {
                                    format!(
                                        "{}-{}-{}",
                                        date,
                                        generation,
                                        std::time::SystemTime::now()
                                            .duration_since(std::time::UNIX_EPOCH)
                                            .map_err(|_| Error::Invalid("システム時計が不正です"))?
                                            .as_nanos()
                                    )
                                };
                                let profiles: Vec<_> = r
                                    .cameras
                                    .iter()
                                    .map(|c| {
                                        CalibrationProfile::from_vr_anchored(
                                            worker.bindings[&c.camera].configuration.clone(),
                                            c,
                                            r,
                                            &date,
                                            &space_id,
                                        )
                                    })
                                    .collect::<std::result::Result<_, _>>()
                                    .map_err(|_| {
                                        Error::Invalid("VR校正結果の保存形式が不正です")
                                    })?;
                                Ok(profiles)
                            })();
                            let _ = reply.send(result);
                            continue;
                        }
                        _ => continue,
                    };
                    if let Err(error) = result {
                        use mocap_calibration::vr_anchored::VrAnchoredError;
                        if matches!(error, VrAnchoredError::Capacity) {
                            worker.collecting.store(false, Ordering::Release);
                            pending = Some(Command::Finish);
                            continue;
                        }
                        worker.failed.store(true, Ordering::Release);
                        worker.fail(match error {
                            VrAnchoredError::Capacity => "collection_capacity",
                            VrAnchoredError::NonMonotonicTime => "capture_time_changed",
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
    fn progress(&self, solver: &VrAnchoredCalibration) {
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
    pub fn vr(&self, v: VrPoseSample) {
        self.feed(Command::Vr(v));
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
            return Err(Error::Invalid("VR校正の収集を開始してください"));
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
        self.canceled.store(true, Ordering::Release);
        self.collecting.store(false, Ordering::Release);
    }
    pub fn is_canceled(&self) -> bool {
        self.canceled.load(Ordering::Acquire)
    }
    pub fn set_phase(&self, phase: &str) {
        if let Ok(mut v) = self.snapshot.write() {
            v["phase"] = json!(phase);
        }
    }
    pub fn fail(&self, error: &str) {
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
        value
    }
}

fn summary(r: &VrAnchoredReport) -> Value {
    json!({"passed":r.passed,"validation":if r.confidence == mocap_calibration::vr_anchored::CalibrationConfidence::SingleCameraUnverified {"single_camera"} else {"cross_camera"},"confidence":r.confidence,"conditioning_ratio":r.conditioning_ratio,"cross_camera":r.cross_camera,
        "failed_gates":r.failed_gates.iter().map(|f|json!({"key":f.camera.map(|k|format!("{}:{}",k.device.0,k.index)),"gate":f.gate})).collect::<Vec<_>>(),
        "cameras":r.cameras.iter().map(|c|json!({"key":format!("{}:{}",c.camera.device.0,c.camera.index),"holdout_median_px":c.holdout.median_px,"holdout_p95_px":c.holdout.p95_px,"lag_ms":c.lag_s*1000.0,"focal_std_px":c.focal_std_px})).collect::<Vec<_>>()})
}

#[cfg(test)]
mod tests {
    use super::*;
    #[tokio::test]
    async fn failed_solver_report_and_cancel_cannot_be_accepted() {
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let bindings = BTreeMap::from([(
            key,
            Binding {
                configuration: calib::configuration(
                    key,
                    ImageSize {
                        width: 1280,
                        height: 720,
                    },
                    "external",
                    true,
                ),
                epoch: CameraEpoch(1),
                session: SessionId(1),
                known: None,
            },
        )]);
        let s = Session::start(
            Config::default(),
            1,
            bindings,
            Arc::new(AtomicBool::new(false)),
        )
        .expect("session");
        s.finish().expect("enqueue finish");
        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        while s.status()["phase"] != "failed" && std::time::Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert_eq!(s.status()["result"]["passed"], false);
        assert_eq!(s.status()["result"]["validation"], "single_camera");
        assert!(s.accept().await.is_err());
        s.cancel();
        assert!(s.finish().is_err());
    }

    #[test]
    fn full_collection_queue_is_an_explicit_failure_without_blocking() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let s = Session {
            generation: 1,
            bindings: Arc::new(BTreeMap::new()),
            retained: Arc::new(BTreeMap::new()),
            snapshot: Arc::new(RwLock::new(json!({"phase":"collecting"}))),
            tx,
            collecting: Arc::new(AtomicBool::new(true)),
            failed: Arc::new(AtomicBool::new(false)),
            canceled: Arc::new(AtomicBool::new(false)),
        };
        let v = VrPoseSample {
            device: VrDevice::Head,
            pose: Pose3::identity(),
            received_at: HostTime(1),
        };
        s.vr(v);
        s.vr(v);
        assert_eq!(s.status()["phase"], "failed");
        assert_eq!(s.status()["error"], "collection_queue_capacity");
        assert!(s.finish().is_err());
    }
}
