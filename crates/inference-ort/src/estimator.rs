//! Synchronous inference intended for a dedicated worker per camera.

use crate::runtime::{ModelSession, RuntimeConfig, error, ort_result};
use mocap_capture::Frame;
use mocap_core::{CameraKey, ImageSize, Observation2D};
use mocap_inference::{
    InferenceError, InferenceTiming, ModelInfo, PersonPose2D, PoseEstimator2D, Roi,
    manifest::OutputSpec,
    postprocess::{self, Detection, SimccOutput},
    preprocess::{self, Affine2D},
    roi::{RoiConfig, RoiTracker},
};
use ort::{
    session::SessionOutputs,
    value::{DynValue, TensorRef},
};
use std::{
    path::PathBuf,
    time::{Duration, Instant},
};

/// Local manifest and weights directory, with optional output order overrides.
#[derive(Debug, Clone)]
pub struct ModelPaths {
    pub manifest: PathBuf,
    pub weights_dir: PathBuf,
    /// SimCC: x,y; heatmap: heatmap; detector: dets,labels.
    /// Empty uses graph output order.
    pub output_names: Vec<String>,
}

/// Raw-score thresholds are model-specific, not probabilities.
#[derive(Debug, Clone)]
pub struct EstimatorConfig {
    pub runtime: RuntimeConfig,
    pub pose: ModelPaths,
    pub detector: Option<ModelPaths>,
    pub roi: RoiConfig,
    pub joint_threshold: f32,
    pub person_class: i64,
    pub detection_threshold: f32,
    pub nms_threshold: Option<f32>,
    /// Minimum overlap with the selected person during redetection.
    pub association_iou: f32,
}

/// RTMW/RTMPose single-person estimator with optional local detector.
pub struct RtmPoseEstimator {
    pose: ModelSession,
    hand: Option<ModelSession>,
    hand_status: &'static str,
    hand_rois: mocap_inference::hand::HandRois,
    detector: Option<ModelSession>,
    tracker: RoiTracker,
    selected: Option<Roi>,
    camera: Option<(CameraKey, ImageSize)>,
    config: EstimatorConfig,
    info: ModelInfo,
}
impl RtmPoseEstimator {
    /// Verify models, build sessions and run synthetic EP probes.
    pub fn new(config: EstimatorConfig) -> Result<Self, InferenceError> {
        Self::new_with_hand(config, None, false)
    }
    /// Optionally refine hands. Missing/invalid assets or rejected EPs disable only this stage.
    pub fn new_with_hand(
        config: EstimatorConfig,
        hand_paths: Option<ModelPaths>,
        hand_refine: bool,
    ) -> Result<Self, InferenceError> {
        if !config.joint_threshold.is_finite()
            || !config.detection_threshold.is_finite()
            || !config.association_iou.is_finite()
            || !(0.0..=1.0).contains(&config.association_iou)
            || config
                .nms_threshold
                .is_some_and(|t| !t.is_finite() || !(0.0..=1.0).contains(&t))
        {
            return Err(error("invalid estimator thresholds"));
        }
        let tracker = RoiTracker::new(config.roi)?;
        let pose = ModelSession::load(
            &config.runtime,
            &config.pose.manifest,
            &config.pose.weights_dir,
            config.pose.output_names.clone(),
        )?;
        if matches!(pose.manifest.output, OutputSpec::DetectorDetsLabels) {
            return Err(error("pose model has detector output"));
        }
        let detector = config
            .detector
            .as_ref()
            .map(|paths| {
                ModelSession::load(
                    &config.runtime,
                    &paths.manifest,
                    &paths.weights_dir,
                    paths.output_names.clone(),
                )
            })
            .transpose()?;
        if detector
            .as_ref()
            .is_some_and(|model| !matches!(model.manifest.output, OutputSpec::DetectorDetsLabels))
        {
            return Err(error("detector model has pose output"));
        }
        let hand = if hand_refine {
            hand_paths
                .as_ref()
                .and_then(|paths| {
                    ModelSession::load(
                        &config.runtime,
                        &paths.manifest,
                        &paths.weights_dir,
                        paths.output_names.clone(),
                    )
                    .ok()
                })
                .filter(|model| {
                    matches!(model.manifest.output, OutputSpec::Simcc { .. })
                        && model.manifest.keypoint_count == 21
                        && model.manifest.joint_mapping.is_empty()
                        && model.manifest.detail_mapping.len() == 21
                        && model
                            .manifest
                            .detail_mapping
                            .iter()
                            .all(|m| m.detail_id < 21)
                })
        } else {
            None
        };
        let hand_status = if !hand_refine {
            "disabled"
        } else if hand.is_some() {
            "ready"
        } else {
            "unavailable"
        };
        let mut execution_provider = if let Some(detector) = &detector {
            format!(
                "pose:{};detector:{}",
                pose.execution_provider, detector.execution_provider
            )
        } else {
            pose.execution_provider.clone()
        };
        execution_provider.push_str(";hand:");
        execution_provider.push_str(
            hand.as_ref()
                .map_or(hand_status, |model| model.execution_provider.as_str()),
        );
        let info = ModelInfo {
            model_id: pose.manifest.model_id.clone(),
            revision: pose.manifest.revision.clone(),
            joint_schema_id: "mocap-semantic-v1".into(),
            execution_provider,
        };
        Ok(Self {
            pose,
            hand,
            hand_status,
            hand_rois: Default::default(),
            detector,
            tracker,
            selected: None,
            camera: None,
            config,
            info,
        })
    }
    /// Availability of the optional stage; failure never stops body inference.
    pub fn hand_refine_status(&self) -> &'static str {
        self.hand_status
    }
    /// Construction/compile/probe duration for all loaded graphs.
    pub fn first_run_time(&self) -> Duration {
        self.pose.first_run_time
            + self
                .hand
                .as_ref()
                .map_or(Duration::ZERO, |model| model.first_run_time)
            + self
                .detector
                .as_ref()
                .map_or(Duration::ZERO, |model| model.first_run_time)
    }
    /// Clear person selection explicitly before selecting a new target.
    pub fn reset_tracking(&mut self) {
        self.tracker.lost();
        self.hand_rois.reset();
        self.selected = None;
        self.camera = None;
    }
}

fn us(duration: Duration) -> u32 {
    duration.as_micros().min(u32::MAX as u128) as u32
}
fn add_time(target: &mut u32, start: Instant) {
    *target = target.saturating_add(us(start.elapsed()));
}

fn output<'a>(
    outputs: &'a SessionOutputs<'_>,
    names: &[String],
    index: usize,
) -> Result<&'a DynValue, InferenceError> {
    let name = names
        .get(index)
        .ok_or_else(|| error("missing output tensor name"))?;
    outputs
        .get(name)
        .ok_or_else(|| error("missing output tensor"))
}

type PosePoints = (Vec<Observation2D>, Vec<mocap_core::DetailObservation2D>);

fn pose_inference(
    model: &mut ModelSession,
    frame: &Frame,
    roi: Roi,
    threshold: f32,
    timing: &mut InferenceTiming,
) -> Result<PosePoints, InferenceError> {
    pose_batch(model, frame, &[roi], threshold, timing)?
        .pop()
        .ok_or_else(|| error("missing pose result"))
}

fn pose_batch(
    model: &mut ModelSession,
    frame: &Frame,
    rois: &[Roi],
    threshold: f32,
    timing: &mut InferenceTiming,
) -> Result<Vec<PosePoints>, InferenceError> {
    if rois.is_empty() || rois.len() > 2 || (rois.len() > 1 && !model.dynamic_batch) {
        return Err(error("unsupported pose batch"));
    }
    let start = Instant::now();
    model.batch_buffer.clear();
    let mut affines = Vec::with_capacity(rois.len());
    for &roi in rois {
        affines.push(preprocess::preprocess(
            frame,
            roi,
            &model.manifest.input,
            1.25,
            &mut model.buffer,
        )?);
        model.batch_buffer.extend_from_slice(&model.buffer);
    }
    add_time(&mut timing.preprocess_us, start);
    let start = Instant::now();
    let mut shape = model.manifest.input.shape;
    shape[0] = rois.len();
    let tensor = ort_result(
        TensorRef::from_array_view((shape, model.batch_buffer.as_slice())),
        "cannot wrap pose input",
    )?;
    let outputs = ort_result(
        model
            .session
            .run(ort::inputs![model.manifest.input.name.as_str()=>tensor]),
        "pose inference failed",
    )?;
    add_time(&mut timing.inference_us, start);
    let start = Instant::now();
    let count = model.manifest.keypoint_count;
    let mut result = Vec::with_capacity(rois.len());
    match model.manifest.output {
        OutputSpec::Simcc { split_ratio } => {
            let (xs, x) = ort_result(
                output(&outputs, &model.output_names, 0)?.try_extract_tensor::<f32>(),
                "invalid SimCC x type",
            )?;
            let (ys, y) = ort_result(
                output(&outputs, &model.output_names, 1)?.try_extract_tensor::<f32>(),
                "invalid SimCC y type",
            )?;
            if xs.len() != 3
                || ys.len() != 3
                || xs[0] != rois.len() as i64
                || ys[0] != xs[0]
                || xs[1] != count as i64
                || ys[1] != count as i64
                || xs[2] <= 0
                || ys[2] <= 0
                || (xs[2] as f32 - shape[3] as f32 * split_ratio).abs() > 0.01
                || (ys[2] as f32 - shape[2] as f32 * split_ratio).abs() > 0.01
            {
                return Err(error("SimCC shape disagrees with manifest"));
            }
            let xb = xs[2] as usize;
            let yb = ys[2] as usize;
            for (i, affine) in affines.into_iter().enumerate() {
                let tensor = SimccOutput {
                    x: &x[i * count * xb..(i + 1) * count * xb],
                    y: &y[i * count * yb..(i + 1) * count * yb],
                    keypoints: count,
                    x_bins: xb,
                    y_bins: yb,
                    split_ratio,
                };
                result.push((
                    postprocess::decode_simcc(
                        tensor,
                        &model.manifest.joint_mapping,
                        affine,
                        threshold,
                    )?,
                    postprocess::decode_simcc_details(
                        tensor,
                        &model.manifest.detail_mapping,
                        affine,
                        threshold,
                    )?,
                ));
            }
        }
        OutputSpec::Heatmap => {
            let (dims, values) = ort_result(
                output(&outputs, &model.output_names, 0)?.try_extract_tensor::<f32>(),
                "invalid heatmap type",
            )?;
            if dims.len() != 4
                || dims[0] != rois.len() as i64
                || dims[1] != count as i64
                || dims[2] <= 0
                || dims[3] <= 0
            {
                return Err(error("invalid heatmap shape"));
            }
            let [h, w] = [dims[2] as usize, dims[3] as usize];
            let sx = shape[3] as f32 / w as f32;
            let sy = shape[2] as f32 / h as f32;
            for (i, affine) in affines.into_iter().enumerate() {
                let affine = Affine2D {
                    a: affine.a * sx,
                    b: affine.b * sy,
                    c: affine.c * sx,
                    d: affine.d * sy,
                    ..affine
                };
                let slice = &values[i * count * h * w..(i + 1) * count * h * w];
                result.push((
                    postprocess::decode_heatmap(
                        slice,
                        [count, h, w],
                        &model.manifest.joint_mapping,
                        affine,
                        threshold,
                    )?,
                    postprocess::decode_heatmap_details(
                        slice,
                        [count, h, w],
                        &model.manifest.detail_mapping,
                        affine,
                        threshold,
                    )?,
                ));
            }
        }
        OutputSpec::DetectorDetsLabels => return Err(error("unexpected detector output")),
    }
    add_time(&mut timing.postprocess_us, start);
    Ok(result)
}

fn detector_inference(
    model: &mut ModelSession,
    frame: &Frame,
    config: &EstimatorConfig,
    timing: &mut InferenceTiming,
) -> Result<Vec<Detection>, InferenceError> {
    let start = Instant::now();
    let affine = preprocess::preprocess(
        frame,
        Roi {
            x: 0.0,
            y: 0.0,
            width: frame.size.width as f32,
            height: frame.size.height as f32,
        },
        &model.manifest.input,
        1.0,
        &mut model.buffer,
    )?;
    add_time(&mut timing.preprocess_us, start);
    let start = Instant::now();
    let tensor = ort_result(
        TensorRef::from_array_view((model.manifest.input.shape, model.buffer.as_slice())),
        "cannot wrap detector input",
    )?;
    let outputs = ort_result(
        model
            .session
            .run(ort::inputs![model.manifest.input.name.as_str()=>tensor]),
        "detector inference failed",
    )?;
    add_time(&mut timing.inference_us, start);
    let start = Instant::now();
    let (ds, dets) = ort_result(
        output(&outputs, &model.output_names, 0)?.try_extract_tensor::<f32>(),
        "invalid detector dets type",
    )?;
    let (ls, labels) = ort_result(
        output(&outputs, &model.output_names, 1)?.try_extract_tensor::<i64>(),
        "invalid detector labels type",
    )?;
    if ds.len() != 3 || ds[0] != 1 || ds[2] != 5 || ls.len() != 2 || ls[0] != 1 || ls[1] != ds[1] {
        return Err(error("invalid detector output shape"));
    }
    let result = postprocess::decode_detector(
        dets,
        labels,
        config.person_class,
        config.detection_threshold,
        config.nms_threshold,
        affine,
    )?;
    add_time(&mut timing.postprocess_us, start);
    Ok(result)
}

fn select_person(detections: &[Detection], anchor: Option<Roi>, min_iou: f32) -> Option<Roi> {
    let candidates: Vec<_> = detections
        .iter()
        .filter(|detection| anchor.is_none_or(|roi| postprocess::iou(roi, detection.roi) > min_iou))
        .collect();
    // Ambiguous scenes need caller selection; never jump to the highest score.
    if candidates.len() == 1 {
        Some(candidates[0].roi)
    } else {
        None
    }
}

impl PoseEstimator2D for RtmPoseEstimator {
    fn info(&self) -> &ModelInfo {
        &self.info
    }
    fn estimate(
        &mut self,
        frame: &Frame,
        roi: Option<Roi>,
    ) -> Result<(Vec<PersonPose2D>, InferenceTiming), InferenceError> {
        if let Some((camera, _)) = self.camera
            && camera != frame.camera
        {
            return Err(error("use a separate estimator per camera"));
        }
        if let Some((_, size)) = self.camera
            && size != frame.size
        {
            // Keep the selected target's normalized location across resolution changes.
            self.selected = self.selected.map(|roi| {
                let sx = frame.size.width as f32 / size.width.max(1) as f32;
                let sy = frame.size.height as f32 / size.height.max(1) as f32;
                Roi {
                    x: roi.x * sx,
                    y: roi.y * sy,
                    width: roi.width * sx,
                    height: roi.height * sy,
                }
            });
            self.tracker.lost();
            self.hand_rois.reset();
        }
        self.camera = Some((frame.camera, frame.size));
        if let Some(roi) = roi {
            preprocess::validate_roi(roi)?;
        }
        let mut timing = InferenceTiming::default();
        // None forces detection by the fixed trait contract. The desktop passes
        // the last ROI between frames, so periodic/loss scheduling remains active.
        let redetect = roi.is_none() || self.tracker.needs_detection(frame.size);
        let chosen = if redetect {
            if let Some(detector) = &mut self.detector {
                let detections = detector_inference(detector, frame, &self.config, &mut timing)?;
                select_person(
                    &detections,
                    self.selected.or(roi),
                    self.config.association_iou,
                )
            } else {
                Some(roi.ok_or_else(|| error("a detector or explicit ROI is required"))?)
            }
        } else {
            self.tracker.current().or(roi)
        };
        let Some(chosen) = chosen else {
            self.tracker.lost();
            self.hand_rois.reset();
            return Ok((Vec::new(), timing));
        };
        if redetect {
            self.tracker.detected(chosen, frame.size)?;
        }
        if self.selected.is_none() {
            self.selected = Some(chosen);
        }
        let (joints, mut details) = match pose_inference(
            &mut self.pose,
            frame,
            chosen,
            self.config.joint_threshold,
            &mut timing,
        ) {
            Ok(joints) => joints,
            Err(error) => {
                self.tracker.lost();
                self.hand_rois.reset();
                return Err(error);
            }
        };
        if let Some(hand) = &mut self.hand {
            let crops: Vec<_> = mocap_core::HandSide::BOTH
                .into_iter()
                .filter_map(|side| {
                    self.hand_rois
                        .update(side, &joints, &details, frame.size)
                        .map(|roi| (side, roi))
                })
                .collect();
            let rois: Vec<_> = crops.iter().map(|(_, roi)| *roi).collect();
            let refined = if rois.is_empty() {
                Ok(Vec::new())
            } else if hand.dynamic_batch {
                pose_batch(hand, frame, &rois, self.config.joint_threshold, &mut timing)
            } else {
                rois.iter()
                    .map(|&roi| {
                        pose_inference(hand, frame, roi, self.config.joint_threshold, &mut timing)
                    })
                    .collect()
            };
            match refined {
                Ok(refined) => {
                    for ((side, _), (_, points)) in crops.into_iter().zip(refined) {
                        mocap_inference::hand::select_refined(&mut details, side, &points);
                    }
                }
                Err(_) => {
                    self.hand = None;
                    self.hand_status = "unavailable";
                    self.hand_rois.reset();
                    if let Some(index) = self.info.execution_provider.find(";hand:") {
                        self.info.execution_provider.truncate(index);
                    }
                    self.info.execution_provider.push_str(";hand:unavailable");
                }
            }
        }
        let start = Instant::now();
        self.tracker.update(&joints, frame.size);
        if let Some(updated) = self.tracker.current() {
            self.selected = Some(updated);
        }
        let people = if joints.is_empty() {
            Vec::new()
        } else {
            vec![PersonPose2D {
                track_id: 1,
                roi: chosen,
                joints,
                details,
            }]
        };
        add_time(&mut timing.postprocess_us, start);
        Ok((people, timing))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::Provider;
    #[test]
    #[ignore = "requires explicitly installed USB assets and a DirectML-capable device"]
    fn directml_usb_pipeline_smoke() {
        let dir = PathBuf::from(std::env::var_os("MOCAP_USB_DATA_DIR").expect("data dir env"));
        let paths = |name: &str| ModelPaths {
            manifest: dir.join("models").join(format!("{name}.json")),
            weights_dir: dir.join("models"),
            output_names: vec![],
        };
        let config = EstimatorConfig {
            runtime: RuntimeConfig {
                dylib: Some(dir.join("runtime/onnxruntime.dll")),
                ..Default::default()
            },
            pose: paths("wholebody"),
            detector: Some(paths("person-detector")),
            roi: RoiConfig::default(),
            joint_threshold: 0.3,
            person_class: 0,
            detection_threshold: 0.5,
            nms_threshold: Some(0.5),
            association_iou: 0.2,
        };
        let mut estimator = RtmPoseEstimator::new(config).expect("load DirectML pipeline");
        println!("observed EPs: {}", estimator.info().execution_provider);
        println!(
            "sessions and first synthetic runs: {:?}",
            estimator.first_run_time()
        );
        let frame = Frame {
            camera: CameraKey {
                device: mocap_core::DeviceId::LOCAL,
                index: 0,
            },
            sequence: 0,
            timestamp: mocap_core::HostTime(0),
            delivered_at: mocap_core::HostTime(0),
            timestamp_kind: mocap_core::TimestampKind::Arrival,
            size: ImageSize {
                width: 640,
                height: 480,
            },
            format: mocap_capture::PixelFormat::Rgb8,
            stride: 640 * 3,
            data: vec![127_u8; 640 * 480 * 3].into(),
        };
        let (people, detection) = estimator.estimate(&frame, None).expect("detector pipeline");
        println!(
            "synthetic detector: {detection:?}; selected people: {}",
            people.len()
        );
        // A flat synthetic image need not contain a person. Exercise the real pose
        // preprocessing/run/decode independently instead of inventing a detection.
        let mut pose_timing = InferenceTiming::default();
        let _ = pose_inference(
            &mut estimator.pose,
            &frame,
            Roi {
                x: 0.0,
                y: 0.0,
                width: 640.0,
                height: 480.0,
            },
            0.3,
            &mut pose_timing,
        )
        .expect("pose synthetic run");
        println!("synthetic explicit-ROI pose: {pose_timing:?}");
    }
    #[test]
    fn ambiguous_or_unrelated_people_are_not_selected() {
        let a = Roi {
            x: 0.0,
            y: 0.0,
            width: 20.0,
            height: 40.0,
        };
        let b = Roi {
            x: 100.0,
            y: 0.0,
            ..a
        };
        let detections = [
            Detection { roi: a, score: 0.5 },
            Detection {
                roi: b,
                score: 0.99,
            },
        ];
        assert!(select_person(&detections, None, 0.2).is_none());
        assert_eq!(select_person(&detections, Some(a), 0.2), Some(a));
        assert!(select_person(&detections[1..], Some(a), 0.2).is_none());
    }
    #[test]
    #[ignore = "requires MOCAP_ORT_DYLIB, MOCAP_POSE_MANIFEST and MOCAP_WEIGHTS_DIR"]
    fn local_runtime_model_smoke() {
        let manifest = std::env::var_os("MOCAP_POSE_MANIFEST")
            .expect("manifest env")
            .into();
        let weights_dir = std::env::var_os("MOCAP_WEIGHTS_DIR")
            .expect("weights env")
            .into();
        let config = EstimatorConfig {
            runtime: RuntimeConfig {
                providers: vec![Provider::Cpu],
                forbid_cpu_fallback: false,
                ..Default::default()
            },
            pose: ModelPaths {
                manifest,
                weights_dir,
                output_names: vec![],
            },
            detector: None,
            roi: RoiConfig::default(),
            joint_threshold: 0.3,
            person_class: 0,
            detection_threshold: 0.5,
            nms_threshold: Some(0.5),
            association_iou: 0.2,
        };
        let mut estimator = RtmPoseEstimator::new(config).expect("load local model");
        assert!(
            estimator
                .info()
                .execution_provider
                .contains("CPUExecutionProvider")
        );
        let size = ImageSize {
            width: 64,
            height: 64,
        };
        let frame = Frame {
            camera: CameraKey {
                device: mocap_core::DeviceId::LOCAL,
                index: 0,
            },
            sequence: 0,
            timestamp: mocap_core::HostTime(0),
            delivered_at: mocap_core::HostTime(0),
            timestamp_kind: mocap_core::TimestampKind::Arrival,
            size,
            format: mocap_capture::PixelFormat::Rgb8,
            stride: 192,
            data: vec![0_u8; 64 * 64 * 3].into(),
        };
        estimator
            .estimate(
                &frame,
                Some(Roi {
                    x: 0.0,
                    y: 0.0,
                    width: 64.0,
                    height: 64.0,
                }),
            )
            .expect("estimate");
    }
}
