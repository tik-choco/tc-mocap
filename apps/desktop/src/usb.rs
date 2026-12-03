//! Blocking device control and per-camera inference, isolated from I/O and fusion.
use crate::{
    Config, Error, Result,
    engine::{Action, Control, Input},
};
use mocap_capture::{CameraSource, CaptureMode, LatestFrame};
use mocap_capture_mf::{DeviceInfo, MfCameraSource};
use mocap_core::*;
use mocap_inference::{PoseEstimator2D, manifest::ModelManifest, roi::RoiConfig};
use mocap_inference_ort::{EstimatorConfig, ModelPaths, RtmPoseEstimator, RuntimeConfig};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU32, Ordering},
    },
    thread::JoinHandle,
    time::Duration,
};

struct Running {
    stop: Arc<AtomicBool>,
    slot: LatestFrame,
    thread: JoinHandle<()>,
}

/// Calibration callback on the camera inference worker; frames are never retained here.
pub(crate) type FrameTap = Arc<dyn Fn(&mocap_capture::Frame, HostTime) + Send + Sync>;
type FrameTaps = Arc<Mutex<BTreeMap<u32, FrameTap>>>;

struct InferencePaths {
    runtime: std::path::PathBuf,
    pose: std::path::PathBuf,
    detector: std::path::PathBuf,
    hand: std::path::PathBuf,
}
fn inference_paths(config: &Config) -> InferencePaths {
    let pose = config
        .model_manifest
        .clone()
        .unwrap_or_else(|| config.data_dir.join("models/wholebody.json"));
    let sibling = pose
        .parent()
        .unwrap_or(std::path::Path::new("."))
        .join("person-detector.json");
    InferencePaths {
        hand: pose
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .join("hand.json"),
        runtime: config
            .ort_dylib
            .clone()
            .unwrap_or_else(|| config.data_dir.join("runtime/onnxruntime.dll")),
        pose,
        detector: if sibling.is_file() {
            sibling
        } else {
            config.data_dir.join("models/person-detector.json")
        },
    }
}
fn model_present(path: &std::path::Path) -> bool {
    // Status polling checks metadata and file presence; initialization hashes weights.
    let Ok(file) = std::fs::File::open(path) else {
        return false;
    };
    let Ok(manifest) =
        serde_json::from_reader::<_, ModelManifest>(std::io::Read::take(file, 1024 * 1024))
    else {
        return false;
    };
    manifest.validate().is_ok()
        && path
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .join(manifest.weights)
            .is_file()
}
/// Setup availability only; device startup separately verifies hashes and actual EPs.
pub(crate) fn usb_inference_status(config: &Config) -> &'static str {
    let paths = inference_paths(config);
    if !paths.runtime.is_file()
        || (config.ort_dylib.is_none()
            && ["DirectML.dll", "onnxruntime_providers_shared.dll"]
                .iter()
                .any(|name| !config.data_dir.join("runtime").join(name).is_file()))
    {
        "runtime_missing"
    } else if !model_present(&paths.pose) || !model_present(&paths.detector) {
        "model_missing"
    } else {
        "ready"
    }
}
fn model_paths(manifest: std::path::PathBuf) -> ModelPaths {
    ModelPaths {
        weights_dir: manifest
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .to_path_buf(),
        manifest,
        output_names: vec![],
    }
}
/// Asset availability only; session creation separately verifies hashes and EPs.
pub(crate) fn hand_asset_status(config: &Config) -> &'static str {
    if model_present(&inference_paths(config).hand) {
        "available"
    } else {
        "unavailable"
    }
}
fn tap_frame(taps: &FrameTaps, frame: &mocap_capture::Frame, now: HostTime) {
    let tap = taps
        .lock()
        .ok()
        .and_then(|taps| taps.get(&frame.camera.index).cloned());
    if let Some(tap) = tap {
        tap(frame, now);
    }
}
/// Device controller; blocking platform calls only run on worker threads.
#[derive(Clone)]
pub(crate) struct Usb {
    config: Config,
    control: Control,
    running: Arc<Mutex<BTreeMap<u32, Running>>>,
    epoch: Arc<AtomicU32>,
    taps: FrameTaps,
}
impl Usb {
    pub fn new(config: Config, control: Control) -> Self {
        Self {
            config,
            control,
            running: Arc::new(Mutex::new(BTreeMap::new())),
            epoch: Arc::new(AtomicU32::new(1)),
            taps: Arc::new(Mutex::new(BTreeMap::new())),
        }
    }
    /// Install or remove a frame tap, including before capture starts.
    #[allow(dead_code)] // Consumed by the calibration integration in the next wave.
    pub fn set_frame_tap(&self, index: u32, tap: Option<FrameTap>) {
        if let Ok(mut taps) = self.taps.lock() {
            if let Some(tap) = tap {
                taps.insert(index, tap);
            } else {
                taps.remove(&index);
            }
        }
    }
    pub async fn devices(&self) -> Result<Value> {
        tokio::task::spawn_blocking(|| {
            let devices=mocap_capture_mf::try_list_devices().map_err(|_|Error::Invalid("USBカメラを列挙できません"))?;
            let mut list=Vec::new();
            for device in devices {let index=device.index;let mut source=MfCameraSource::open(device).map_err(|_|Error::Invalid("USBカメラを開けません"))?;
                let modes=source.modes().map_err(|_|Error::Invalid("撮影モードを取得できません"))?;source.stop();
                list.push(json!({"index":index,"label":format!("USB camera {index}"),"modes":modes.iter().map(mode_json).collect::<Vec<_>>()}));}
            Ok(json!(list))
        }).await.map_err(|_|Error::Stopped)?
    }
    pub async fn start(&self, index: u32, width: u32, height: u32, fps: f64) -> Result<Value> {
        if width == 0 || height == 0 || !fps.is_finite() || fps <= 0.0 {
            return Err(Error::Invalid("撮影モードが不正です"));
        }
        match usb_inference_status(&self.config) {
            "runtime_missing" => {
                return Err(Error::Invalid(
                    "USB推論ランタイムをセットアップしてください",
                ));
            }
            "model_missing" => {
                return Err(Error::Invalid("USB推論モデルをセットアップしてください"));
            }
            _ => {}
        }
        if !self.control.output.load(Ordering::Acquire) {
            return Err(Error::Invalid("緊急停止を解除してください"));
        }
        let this = self.clone();
        let (tx, rx) = tokio::sync::oneshot::channel();
        tokio::task::spawn_blocking(move || -> Result<()> {
            let mut running = this.running.lock().map_err(|_| Error::Stopped)?;
            if running.contains_key(&index) {
                return Err(Error::Invalid("カメラは取得中です"));
            }
            let device = mocap_capture_mf::try_list_devices()
                .map_err(|_| Error::Invalid("USBカメラを列挙できません"))?
                .into_iter()
                .find(|d| d.index == index)
                .ok_or(Error::Invalid("カメラが見つかりません"))?;
            let stop = Arc::new(AtomicBool::new(false));
            let slot = LatestFrame::new();
            let config = this.config.clone();
            let control = this.control.clone();
            let epoch = CameraEpoch(this.epoch.fetch_add(1, Ordering::Relaxed));
            let thread_stop = stop.clone();
            let thread_slot = slot.clone();
            let taps = this.taps.clone();
            let thread = std::thread::Builder::new()
                .name(format!("usb-control-{index}"))
                .spawn(move || {
                    camera(
                        device,
                        (width, height, fps),
                        config,
                        control,
                        epoch,
                        thread_stop,
                        thread_slot,
                        taps,
                        tx,
                    );
                })?;
            running.insert(index, Running { stop, slot, thread });
            Ok(())
        })
        .await
        .map_err(|_| Error::Stopped)??;
        rx.await.map_err(|_| Error::Stopped)?
    }
    pub async fn stop(&self, index: u32) -> Result<Value> {
        let this = self.clone();
        tokio::task::spawn_blocking(move || {
            if let Some(r) = this
                .running
                .lock()
                .map_err(|_| Error::Stopped)?
                .remove(&index)
            {
                r.stop.store(true, Ordering::Release);
                r.slot.close();
                let _ = r.thread.join();
            }
            Ok(json!({"ok":true}))
        })
        .await
        .map_err(|_| Error::Stopped)?
    }
    pub fn stop_all(&self) {
        if let Ok(running) = self.running.try_lock() {
            for r in running.values() {
                r.stop.store(true, Ordering::Release);
                r.slot.close();
            }
        }
    }
    pub async fn shutdown(&self) {
        self.stop_all();
        let indices: Vec<_> = self
            .running
            .lock()
            .map(|r| r.keys().copied().collect())
            .unwrap_or_default();
        for index in indices {
            let _ = self.stop(index).await;
        }
    }
}
fn mode_json(mode: &CaptureMode) -> Value {
    json!({"width":mode.size.width,"height":mode.size.height,"fps":mode.fps_num as f64/mode.fps_den.max(1) as f64,"format":match mode.format {mocap_capture::PixelFormat::Nv12=>"NV12",mocap_capture::PixelFormat::Yuy2=>"YUY2",mocap_capture::PixelFormat::Bgra8=>"BGRA8",mocap_capture::PixelFormat::Rgb8=>"RGB8",mocap_capture::PixelFormat::Mjpeg=>"MJPEG"}})
}
#[allow(clippy::too_many_arguments)]
fn camera(
    device: DeviceInfo,
    request: (u32, u32, f64),
    config: Config,
    control: Control,
    epoch: CameraEpoch,
    stop: Arc<AtomicBool>,
    slot: LatestFrame,
    taps: FrameTaps,
    reply: tokio::sync::oneshot::Sender<Result<Value>>,
) {
    let key = device.camera_key();
    let prepare = || -> Result<_> {
        let mut source =
            MfCameraSource::open(device).map_err(|_| Error::Invalid("USBカメラを開けません"))?;
        let mode = source
            .modes()
            .map_err(|_| Error::Invalid("撮影モードを取得できません"))?
            .into_iter()
            .find(|m| mode_matches(m, request))
            .ok_or(Error::Invalid("要求した撮影モードは利用できません"))?;
        if !control.output.load(Ordering::Acquire) || stop.load(Ordering::Acquire) {
            return Err(Error::Stopped);
        }
        let descriptor = source
            .start(mode, slot.clone())
            .map_err(|_| Error::Invalid("USB取得を開始できません"))?;
        let actual = descriptor
            .active_mode
            .ok_or(Error::Invalid("撮影モードが確定していません"))?;
        Ok((source, actual, descriptor))
    };
    let (mut source, actual, descriptor) = match prepare() {
        Ok(v) => v,
        Err(error) => {
            let _ = reply.send(Err(error));
            return;
        }
    };
    let inference_slot = slot.clone();
    let inference_control = control.clone();
    let inference_stop = stop.clone();
    let inference = std::thread::Builder::new()
        .name(format!("usb-inference-{}", key.index))
        .spawn(move || {
            let mut assets = asset_signature(&config);
            let estimator = create_estimator(&config);
            let mut estimator = match estimator {
                Ok(e) => e,
                Err(error) => {
                    let _ = reply.send(Err(error));
                    inference_stop.store(true, Ordering::Release);
                    return;
                }
            };
            let mut response = mode_json(&actual);
            response["hand_refine"] = estimator.hand_refine_status().into();
            let _ = reply.send(Ok(response));
            inference_control.notify(Action::CameraControls(key, descriptor.controls.clone()));
            inference_control.notify(Action::CameraConfiguration(
                crate::engine::calib::configuration(
                    key,
                    actual.size,
                    "external",
                    descriptor.controls.focus_locked == Some(true),
                ),
            ));
            inference_control.notify(Action::CameraReady(
                key,
                SessionId(epoch.0 as u64),
                epoch,
                ClockId(0),
                true,
            ));
            let mut roi_hint = None;
            let mut asset_check = std::time::Instant::now();
            while !inference_stop.load(Ordering::Acquire)
                && inference_control.output.load(Ordering::Acquire)
                && !inference_control.stop.load(Ordering::Acquire)
            {
                let Some(frame) = inference_slot.wait_take(Duration::from_millis(30)) else {
                    continue;
                };
                if asset_check.elapsed() >= Duration::from_secs(1) {
                    asset_check = std::time::Instant::now();
                    let current = asset_signature(&config);
                    match reload_if_changed(&mut estimator, &mut assets, current, || {
                        create_estimator(&config)
                    }) {
                        Ok(true) => roi_hint = None,
                        Ok(false) => {}
                        Err(_) => {
                            asset_check += Duration::from_secs(9);
                            tracing::warn!("USB model reload failed; keeping current estimator");
                        }
                    }
                }
                tap_frame(&taps, &frame, HostClock::now());
                let Ok((people, _)) = estimator.estimate(&frame, roi_hint) else {
                    roi_hint = None;
                    tracing::warn!("USB inference failed");
                    continue;
                };
                let Some(person) = people.into_iter().next() else {
                    roi_hint = None;
                    continue;
                };
                roi_hint = Some(person.roi);
                let now = HostClock::now();
                let revision = config
                    .camera_configurations
                    .iter()
                    .find(|c| c.camera == key)
                    .map(|_| 1)
                    .unwrap_or(0);
                let obs = Pose2DObservation {
                    details: person.details,
                    camera: key,
                    epoch,
                    sequence: frame.sequence,
                    model_id: estimator.info().model_id.clone(),
                    intrinsics_revision: revision,
                    image_size: frame.size,
                    frame_time: frame.timestamp,
                    frame_time_uncertainty_ns: match frame.timestamp_kind {
                        TimestampKind::Sensor => 1_000_000,
                        TimestampKind::Driver => 10_000_000,
                        _ => 1_000_000_000,
                    },
                    timestamp_kind: frame.timestamp_kind,
                    received_at: now,
                    joints: person.joints,
                };
                let _ = inference_control.input.try_send(Input::Observation(obs));
            }
        });
    while !stop.load(Ordering::Acquire)
        && control.output.load(Ordering::Acquire)
        && !control.stop.load(Ordering::Acquire)
    {
        if source.check_health().is_err() {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    source.stop();
    stop.store(true, Ordering::Release);
    slot.close();
    if let Ok(thread) = inference {
        let _ = thread.join();
    }
    control.notify(Action::CameraLost(key));
}
fn create_estimator(config: &Config) -> Result<RtmPoseEstimator> {
    let paths = inference_paths(config);
    RtmPoseEstimator::new_with_hand(
        EstimatorConfig {
            runtime: RuntimeConfig {
                dylib: Some(paths.runtime),
                ..Default::default()
            },
            pose: model_paths(paths.pose),
            detector: Some(model_paths(paths.detector)),
            roi: RoiConfig::default(),
            joint_threshold: 0.3,
            person_class: 0,
            detection_threshold: 0.5,
            nms_threshold: Some(0.5),
            association_iou: 0.2,
        },
        Some(model_paths(paths.hand)),
        true,
    )
    .map_err(|_| Error::Invalid("推論モデルを初期化できません"))
}

/// Publish a replacement only after successful initialization.
pub(super) fn reload_if_changed<T>(
    estimator: &mut T,
    assets: &mut Vec<u8>,
    current: Vec<u8>,
    create: impl FnOnce() -> Result<T>,
) -> Result<bool> {
    if *assets == current {
        return Ok(false);
    }
    let updated = create()?;
    *estimator = updated;
    *assets = current;
    Ok(true)
}

/// Small metadata signature, checked away from the capture callback.
pub(super) fn asset_signature(config: &Config) -> Vec<u8> {
    let paths = inference_paths(config);
    let mut signature = Vec::new();
    for path in [&paths.pose, &paths.detector, &paths.hand] {
        if let Ok(file) = std::fs::File::open(path) {
            let mut bytes = Vec::new();
            let _ =
                std::io::Read::read_to_end(&mut std::io::Read::take(file, 1024 * 1024), &mut bytes);
            signature.extend(bytes.len().to_le_bytes());
            signature.extend(bytes);
        }
    }
    let hand = paths.hand.with_extension("onnx");
    if let Ok(meta) = std::fs::metadata(hand) {
        signature.extend(meta.len().to_le_bytes());
        if let Ok(time) = meta.modified().and_then(|t| {
            t.duration_since(std::time::UNIX_EPOCH)
                .map_err(std::io::Error::other)
        }) {
            signature.extend(time.as_nanos().to_le_bytes());
        }
    }
    signature
}
fn mode_matches(mode: &CaptureMode, request: (u32, u32, f64)) -> bool {
    mode.size.width == request.0
        && mode.size.height == request.1
        && mode.fps_den != 0
        && (mode.fps_num as f64 / mode.fps_den as f64 - request.2).abs() < 1e-6
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reload_failure_keeps_working_session_and_can_retry() {
        let mut estimator = "body";
        let mut assets = vec![1];
        assert!(
            reload_if_changed(&mut estimator, &mut assets, vec![2], || Err(Error::Stopped))
                .is_err()
        );
        assert_eq!(estimator, "body");
        assert_eq!(assets, vec![1]);
        assert!(reload_if_changed(&mut estimator, &mut assets, vec![2], || Ok("details")).unwrap());
        assert_eq!(estimator, "details");
        assert_eq!(assets, vec![2]);
    }
    #[test]
    fn setup_status_uses_default_paths_and_requires_both_models() {
        let dir = std::env::temp_dir().join(format!("mocap-usb-status-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("runtime")).expect("runtime dir");
        std::fs::create_dir_all(dir.join("models")).expect("model dir");
        let mut config = Config {
            data_dir: dir.clone(),
            ..Default::default()
        };
        assert_eq!(usb_inference_status(&config), "runtime_missing");
        for name in [
            "onnxruntime.dll",
            "DirectML.dll",
            "onnxruntime_providers_shared.dll",
        ] {
            std::fs::write(dir.join("runtime").join(name), b"test").expect("DLL presence");
        }
        assert_eq!(usb_inference_status(&config), "model_missing");
        for (json, name) in [
            (
                include_str!("../../../models/manifests/wholebody.rtmw-dw-l-m.json"),
                "wholebody",
            ),
            (
                include_str!("../../../models/manifests/person-detector.yolox-tiny-humanart.json"),
                "person-detector",
            ),
        ] {
            std::fs::write(dir.join("models").join(format!("{name}.json")), json)
                .expect("manifest");
            std::fs::write(dir.join("models").join(format!("{name}.onnx")), b"test")
                .expect("weight presence");
        }
        assert_eq!(usb_inference_status(&config), "ready");
        config.ort_dylib = Some(dir.join("runtime/onnxruntime.dll"));
        config.model_manifest = Some(dir.join("models/wholebody.json"));
        assert_eq!(usb_inference_status(&config), "ready");
        config.model_manifest = Some(dir.join("missing.json"));
        assert_eq!(usb_inference_status(&config), "model_missing");
        std::fs::remove_dir_all(dir).expect("cleanup test directory");
    }
    #[test]
    fn frame_tap_runs_without_holding_the_registration_lock() {
        let taps: FrameTaps = Arc::new(Mutex::new(BTreeMap::new()));
        let registry = taps.clone();
        taps.lock().expect("lock").insert(
            2,
            Arc::new(move |frame, time| {
                assert_eq!(frame.sequence, 7);
                assert_eq!(time, HostTime(42));
                registry
                    .lock()
                    .expect("callback can remove itself")
                    .remove(&2);
            }),
        );
        let frame = mocap_capture::Frame {
            camera: CameraKey {
                device: DeviceId::LOCAL,
                index: 2,
            },
            sequence: 7,
            timestamp: HostTime(1),
            delivered_at: HostTime(2),
            timestamp_kind: TimestampKind::Driver,
            size: ImageSize {
                width: 1,
                height: 1,
            },
            format: mocap_capture::PixelFormat::Rgb8,
            stride: 3,
            data: vec![0; 3].into(),
        };
        tap_frame(&taps, &frame, HostTime(42));
        assert!(taps.lock().expect("lock").is_empty());
        tap_frame(&taps, &frame, HostTime(43));
    }
    #[test]
    fn fractional_capture_rate_is_matched_without_integer_truncation() {
        let mode = CaptureMode {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            format: mocap_capture::PixelFormat::Nv12,
            fps_num: 30_000,
            fps_den: 1001,
        };
        assert!(mode_matches(&mode, (1280, 720, 30_000.0 / 1001.0)));
        assert!(!mode_matches(&mode, (1280, 720, 29.0)));
        assert!(!mode_matches(&mode, (1280, 720, 30.0)));
        assert!(!mode_matches(
            &CaptureMode { fps_den: 0, ..mode },
            (1280, 720, 30.0)
        ));
    }
}
