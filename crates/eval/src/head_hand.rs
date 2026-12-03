//! Aggregate-only detail replay. No truth is supplied to the fusion engine.

use crate::{DISCLAIMER, EvalError};
use mocap_body_fusion::{BodyFusion, FusionConfig, FusionOutput};
use mocap_core::{
    DetailPoint, HandSide, HeadSource, HostTime, Joint, Pose3, Vec3, VrDevice, VrPoseSample,
};
use mocap_synthetic_input::{
    detail::DetailConfig,
    motion::{GroundTruth, Motion},
    observe::Observer,
    rig::{Resolution, ring},
    skeleton::Skeleton,
};
use serde::{Deserialize, Serialize};
use std::{collections::VecDeque, time::Instant};

/// Nearest-rank quantiles; missing estimates never become zero errors.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Quantiles {
    pub samples: usize,
    pub p50: Option<f64>,
    pub p95: Option<f64>,
}

impl Quantiles {
    fn new(values: &[f64]) -> Self {
        let mut sorted = values.to_vec();
        sorted.sort_by(f64::total_cmp);
        let rank = |q: f64| {
            (!sorted.is_empty()).then(|| sorted[(q * sorted.len() as f64).ceil() as usize - 1])
        };
        Self {
            samples: sorted.len(),
            p50: rank(0.5),
            p95: rank(0.95),
        }
    }
}

/// One camera-count/source fixture. Hand errors retain anatomical left/right.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HeadHandReport {
    pub cameras: usize,
    pub vr: bool,
    pub fault: bool,
    pub evaluated_frames: usize,
    pub head_rotation_error_deg: Quantiles,
    /// Sources in Vr, Face, Body order, including bounded held estimates.
    pub head_sources: [usize; 3],
    pub missing_head_frames: usize,
    /// Anatomical left/right, five tips each. Absolute world position error.
    pub fingertip_position_error_mm: [Quantiles; 2],
    pub missing_fingertip_samples: [usize; 2],
    /// Subtract each hand's own wrist before comparison; no rotation or scale fit.
    pub wrist_relative_fingertip_error_mm: [Quantiles; 2],
    pub missing_wrist_relative_fingertip_samples: [usize; 2],
    /// Nonthumb PIP/DIP flexion; thumb MCP/IP (two angles per finger).
    pub finger_joint_angle_error_deg: [Quantiles; 2],
    pub missing_joint_angle_samples: [usize; 2],
    /// Left/right, then thumb/index/middle/ring/little. Three unsigned 3D bends;
    /// the palm-referenced base bend also includes abduction.
    pub finger_curl_error_deg: [[Quantiles; 5]; 2],
    pub missing_curl_samples: [[usize; 5]; 2],
    pub fusion_step_ms: Quantiles,
    pub fault_windows: Vec<DetailFaultWindow>,
}

/// Separate fault windows retain availability alongside conditional errors.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetailFaultWindow {
    pub name: String,
    pub start_s: f64,
    pub end_s: f64,
    pub frames: usize,
    pub head_rotation_error_deg: Quantiles,
    pub head_sources: [usize; 3],
    pub missing_head_frames: usize,
    pub fingertip_position_error_mm: [Quantiles; 2],
    pub missing_fingertip_samples: [usize; 2],
}

/// Synthetic detail sweep and paired production-engine timing ablation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HeadHandSuiteReport {
    pub disclaimer: String,
    pub seed: u64,
    pub build_profile: String,
    pub fixture: String,
    pub reports: Vec<HeadHandReport>,
    pub four_camera_no_details_step_ms: Quantiles,
    pub four_camera_details_step_ms: Quantiles,
    pub added_step_p95_ms: Option<f64>,
    pub limitations: Vec<String>,
}

#[derive(Default)]
struct Samples {
    frames: usize,
    head: Vec<f64>,
    sources: [usize; 3],
    missing_head: usize,
    tips: [Vec<f64>; 2],
    missing_tips: [usize; 2],
    wrist_relative_tips: [Vec<f64>; 2],
    missing_wrist_relative_tips: [usize; 2],
    angles: [Vec<f64>; 2],
    missing_angles: [usize; 2],
    curls: [[Vec<f64>; 5]; 2],
    missing_curls: [[usize; 5]; 2],
    steps: Vec<f64>,
}

impl Samples {
    fn record(&mut self, output: &FusionOutput, truth: &GroundTruth) {
        let truth = truth.details.as_ref().expect("detail fixture enabled");
        self.frames += 1;
        if let Some(head) = output.head {
            self.head
                .push(head.rotation.angle_to(&truth.head.rotation).to_degrees());
            self.sources[match head.source {
                HeadSource::Vr => 0,
                HeadSource::Face => 1,
                HeadSource::Body => 2,
            }] += 1;
        } else {
            self.missing_head += 1;
        }
        for side in HandSide::BOTH {
            let i = side.index();
            let points = output.hands[i].as_ref().map(|hand| &hand.points);
            for tip in [4, 8, 12, 16, 20] {
                if let Some(p) = points.and_then(|points| points[tip]) {
                    self.tips[i].push((p - truth.hands[i][tip]).norm() * 1000.0);
                } else {
                    self.missing_tips[i] += 1;
                }
                if let Some((tip_point, wrist)) = points.and_then(|p| p[tip].zip(p[0])) {
                    let error = (tip_point - wrist) - (truth.hands[i][tip] - truth.hands[i][0]);
                    self.wrist_relative_tips[i].push(error.norm() * 1000.0);
                } else {
                    self.missing_wrist_relative_tips[i] += 1;
                }
            }
            for base in [1, 5, 9, 13, 17] {
                for start in [base, base + 1] {
                    let predicted =
                        points.and_then(|p| Some([p[start]?, p[start + 1]?, p[start + 2]?]));
                    let reference = [
                        truth.hands[i][start],
                        truth.hands[i][start + 1],
                        truth.hands[i][start + 2],
                    ];
                    if let Some(error) = predicted
                        .and_then(angle)
                        .zip(angle(reference))
                        .map(|(a, b)| (a - b).abs().to_degrees())
                    {
                        self.angles[i].push(error);
                    } else {
                        self.missing_angles[i] += 1;
                    }
                }
                let finger = (base - 1) / 4;
                let predicted = points.and_then(|p| finger_curl(p, finger));
                let reference = truth.hands[i].map(Some);
                if let Some((a, b)) = predicted.zip(finger_curl(&reference, finger)) {
                    self.curls[i][finger].push((a - b).abs().to_degrees());
                } else {
                    self.missing_curls[i][finger] += 1;
                }
            }
        }
    }
}

fn angle(p: [Vec3; 3]) -> Option<f64> {
    let a = p[0] - p[1];
    let b = p[2] - p[1];
    let norm = a.norm() * b.norm();
    (norm.is_finite() && norm > 1e-12).then(|| (a.dot(&b) / norm).clamp(-1.0, 1.0).acos())
}

// Geometric curl sums unsigned 3D bends, not a fitted gesture parameter. MCP compares
// palm distal wrist->middle MCP with proximal phalanx. Thumb uses wrist->CMC.
// The base bend includes abduction, not only sagittal flexion.
fn finger_curl(points: &[Option<Vec3>; 21], finger: usize) -> Option<f64> {
    let base = 1 + finger * 4;
    let p = [
        points[base]?,
        points[base + 1]?,
        points[base + 2]?,
        points[base + 3]?,
    ];
    let palm = if finger == 0 {
        p[0] - points[0]?
    } else {
        points[9]? - points[0]?
    };
    let mcp = angle([p[0] - palm, p[0], p[1]])?;
    Some(3.0 * std::f64::consts::PI - mcp - angle([p[0], p[1], p[2]])? - angle([p[1], p[2], p[3]])?)
}

#[derive(Clone, Copy)]
struct Fixture {
    resolution: Resolution,
    radius_m: f64,
    hand_noise_px: f64,
}

impl Default for Fixture {
    fn default() -> Self {
        Self {
            resolution: Resolution::Hd720,
            radius_m: 3.0,
            hand_noise_px: 4.0,
        }
    }
}

fn truth_at(skeleton: &Skeleton, time_s: f64) -> GroundTruth {
    let mut truth = Motion::Stand.sample(skeleton, time_s);
    DetailConfig {
        enabled: true,
        animate_body_head: true,
    }
    .apply(&mut truth);
    truth
}

fn run(
    cameras: usize,
    vr: bool,
    faults: bool,
    details: bool,
    duration_s: f64,
) -> Result<HeadHandReport, EvalError> {
    run_fixture(cameras, vr, faults, details, duration_s, Fixture::default())
}

fn run_fixture(
    cameras: usize,
    vr: bool,
    faults: bool,
    details: bool,
    duration_s: f64,
    fixture: Fixture,
) -> Result<HeadHandReport, EvalError> {
    let skeleton = Skeleton::default();
    let mut rig = ring(
        4,
        fixture.radius_m,
        1.2,
        skeleton.height_m,
        fixture.resolution,
    )?;
    rig.truncate(cameras);
    let mut fusion = BodyFusion::new(FusionConfig::default());
    for camera in &mut rig {
        camera.stream.pixel_noise_std = 1.0;
        camera.stream.details_enabled = true;
        camera.stream.face_pixel_noise_std = Some(3.0);
        camera.stream.hand_pixel_noise_std = Some(fixture.hand_noise_px);
        camera.stream.detail_dropout = 0.05;
        camera.stream.detail_occlusion_radius_px = 2.0;
        if !fusion.set_camera(camera.key, camera.model, 1.0) {
            return Err(EvalError::Camera);
        }
    }
    let mut observers: Vec<_> = (0..cameras)
        .map(|i| Observer::new(20261114 + i as u64))
        .collect();
    let mut pending = VecDeque::new();
    let mut output = FusionOutput::default();
    let mut samples = Samples::default();
    let windows = [
        ("one_camera_hand_swap", 3.0, 5.0),
        ("all_face_details_absent", 6.0, 7.5),
        ("all_hands_absent", 9.0, 9.8),
    ];
    let mut fault_samples: [Samples; 3] = std::array::from_fn(|_| Samples::default());
    for tick in 0..=(duration_s * 60.0).round() as usize {
        let t = tick as f64 / 60.0;
        let now = HostTime::from_secs_f64(t);
        let truth = truth_at(&skeleton, t);
        if tick % 2 == 0 {
            for (i, (observer, camera)) in observers.iter_mut().zip(&rig).enumerate() {
                let mut observation = observer
                    .observe(camera, &truth, tick as u64 / 2 + 1)
                    .observation;
                if faults && (3.0..5.0).contains(&t) && i == 0 {
                    for d in &mut observation.details {
                        if let Some((side, point)) = d.point.hand_point() {
                            let swapped = if side == HandSide::Left {
                                HandSide::Right
                            } else {
                                HandSide::Left
                            };
                            d.point = DetailPoint::hand(swapped, point).expect("valid hand point");
                        }
                    }
                }
                if faults && (6.0..7.5).contains(&t) {
                    observation.details.retain(|d| !d.point.is_face());
                }
                if faults && (9.0..9.8).contains(&t) {
                    observation.details.retain(|d| d.point.is_face());
                }
                if !details {
                    observation.details.clear();
                }
                pending.push_back(observation);
            }
        }
        while pending.front().is_some_and(|p| p.received_at <= now) {
            assert!(
                fusion.push_observation(pending.pop_front().expect("queued frame")),
                "fixture frame rejected"
            );
        }
        if vr {
            let previous = truth_at(&skeleton, (t - 0.01).max(0.0));
            let rotation = previous
                .details
                .as_ref()
                .expect("details enabled")
                .head
                .rotation;
            assert!(fusion.push_vr(VrPoseSample {
                device: VrDevice::Head,
                pose: Pose3 {
                    position: previous.joints[Joint::Nose.index()]
                        - rotation * FusionConfig::default().head_joint_offset,
                    rotation
                },
                received_at: now,
            }));
        }
        let start = Instant::now();
        fusion.step_into(now, &mut output);
        let step_ms = start.elapsed().as_secs_f64() * 1000.0;
        if t >= 1.25 {
            samples.record(&output, &truth);
            samples.steps.push(step_ms);
            if faults {
                for (i, (_, start, end)) in windows.iter().enumerate() {
                    if (*start..*end).contains(&t) {
                        fault_samples[i].record(&output, &truth);
                    }
                }
            }
        }
    }
    let fault_windows = if faults {
        windows
            .into_iter()
            .zip(fault_samples)
            .map(|((name, start_s, end_s), s)| DetailFaultWindow {
                name: name.into(),
                start_s,
                end_s,
                frames: s.frames,
                head_rotation_error_deg: Quantiles::new(&s.head),
                head_sources: s.sources,
                missing_head_frames: s.missing_head,
                fingertip_position_error_mm: s.tips.each_ref().map(|p| Quantiles::new(p)),
                missing_fingertip_samples: s.missing_tips,
            })
            .collect()
    } else {
        Vec::new()
    };
    Ok(HeadHandReport {
        cameras,
        vr,
        fault: faults,
        evaluated_frames: samples.frames,
        head_rotation_error_deg: Quantiles::new(&samples.head),
        head_sources: samples.sources,
        missing_head_frames: samples.missing_head,
        fingertip_position_error_mm: samples.tips.each_ref().map(|p| Quantiles::new(p)),
        missing_fingertip_samples: samples.missing_tips,
        wrist_relative_fingertip_error_mm: samples
            .wrist_relative_tips
            .each_ref()
            .map(|p| Quantiles::new(p)),
        missing_wrist_relative_fingertip_samples: samples.missing_wrist_relative_tips,
        finger_joint_angle_error_deg: samples.angles.each_ref().map(|p| Quantiles::new(p)),
        missing_joint_angle_samples: samples.missing_angles,
        finger_curl_error_deg: samples
            .curls
            .each_ref()
            .map(|hand| hand.each_ref().map(|p| Quantiles::new(p))),
        missing_curl_samples: samples.missing_curls,
        fusion_step_ms: Quantiles::new(&samples.steps),
        fault_windows,
    })
}

/// One apparent-hand-size setting, with full-image coordinates and fixed noise.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HandSizeReport {
    pub name: String,
    pub resolution: Resolution,
    pub radius_m: f64,
    pub hand_noise_px: f64,
    /// Pooled cameras/frames, per anatomical side; truth bounding-box diagonal.
    pub projected_hand_span_px: [Quantiles; 2],
    pub reports: Vec<HeadHandReport>,
}

/// Crop-refinement noise assumption is explicit and does not measure a detector.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HandSweepReport {
    pub disclaimer: String,
    pub assumption: String,
    pub settings: Vec<HandSizeReport>,
}

/// Small/medium/large apparent hands at 1/2/4 nested cameras, no VR anchors.
pub fn evaluate_hand_sweep() -> Result<HandSweepReport, EvalError> {
    let mut settings = Vec::new();
    for (name, resolution, radius_m) in [
        ("small", Resolution::Hd720, 3.0),
        ("medium", Resolution::Hd1080, 2.0),
        ("large", Resolution::Hd1080, 1.0),
    ] {
        let fixture = Fixture {
            resolution,
            radius_m,
            hand_noise_px: 1.5,
        };
        let skeleton = Skeleton::default();
        let rig = ring(4, radius_m, 1.2, skeleton.height_m, resolution)?;
        let mut spans: [Vec<f64>; 2] = Default::default();
        for tick in 75..=720 {
            let truth = truth_at(&skeleton, tick as f64 / 60.0);
            let truth = truth.details.expect("detail fixture");
            for camera in &rig {
                for side in HandSide::BOTH {
                    let pixels: Option<Vec<_>> = truth.hands[side.index()]
                        .iter()
                        .map(|p| camera.model.project(&(*p).into()))
                        .collect();
                    if let Some(pixels) = pixels {
                        let min_u = pixels.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
                        let min_v = pixels.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
                        let max_u = pixels.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
                        let max_v = pixels.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
                        spans[side.index()].push((max_u - min_u).hypot(max_v - min_v));
                    }
                }
            }
        }
        let reports = [1, 2, 4]
            .into_iter()
            .map(|cameras| run_fixture(cameras, false, false, true, 12.0, fixture))
            .collect::<Result<Vec<_>, _>>()?;
        settings.push(HandSizeReport {
            name: name.into(),
            resolution,
            radius_m,
            hand_noise_px: fixture.hand_noise_px,
            projected_hand_span_px: spans.each_ref().map(|p| Quantiles::new(p)),
            reports,
        });
    }
    Ok(HandSweepReport { disclaimer: DISCLAIMER.into(),
        assumption: "Synthetic crop-refinement assumption: independent hand sigma 1.5 full-image px; body/face sigma 1/3 px; 5% detail dropout; 2 px detail occlusion; exact calibration; 12 s with 1.25 s warmup. Geometric curl sums unsigned MCP/PIP/DIP bends using wrist->middle MCP palm direction; thumb sums wrist->CMC/proximal, MCP and IP bends. The base bend includes abduction, not exact signed sagittal flexion or fitter angle sum. Errors include held estimates and condition on availability; no twist metric or detector accuracy claim.".into(), settings })
}

/// Run 1/2/4-camera VR/no-VR detail accuracy, faults, and paired timing ablation.
pub fn evaluate_head_hand_suite() -> Result<HeadHandSuiteReport, EvalError> {
    let mut reports = Vec::new();
    for cameras in [1, 2, 4] {
        for vr in [false, true] {
            reports.push(run(cameras, vr, false, true, 12.0)?);
        }
    }
    reports.push(run(4, false, true, true, 12.0)?);
    let baseline = run(4, false, false, false, 36.0)?.fusion_step_ms;
    let details = run(4, false, false, true, 36.0)?.fusion_step_ms;
    let added = baseline.p95.zip(details.p95).map(|(b, d)| d - b);
    Ok(HeadHandSuiteReport {
        disclaimer: DISCLAIMER.into(), seed: 20261114,
        build_profile: if cfg!(debug_assertions) { "debug" } else { "release" }.into(),
        fixture: "12 s, 60 Hz fusion; 30 Hz 720p capture; 20 ms delivery (60 Hz polling); nested front/side/back/opposite-side cameras; independent Gaussian body/face/hand noise sigma 1/3/4 px; 5% detail dropout; 2 px detail occlusion radius; fixed world errors; accuracy starts at 1.25 s".into(),
        reports, four_camera_no_details_step_ms: baseline, four_camera_details_step_ms: details, added_step_p95_ms: added,
        limitations: vec!["No real camera, inference, hardware, VR device or output receiver was tested.".into(),
            "Calibration is exact and anatomy is generic and near the model priors; individual anatomy, detector bias, facial expressions and opaque-surface visibility are not modeled.".into(),
            "Details use the latest available camera frame without subframe interpolation; capture/delivery age and held poses contribute to motion error.".into(),
            "Errors are conditional on available estimates; missing head/tips/angles/curls are counted separately. Held and anatomically inferred estimates remain in error distributions.".into(),
            "VR head sample is noiseless with 10 ms motion delay; camera-only fingers receive no VR wrist anchors.".into(),
            "Timing is step_into only, same production engine with detail vectors cleared/intact, 1.25 s warmup and 2,086 measured steps per 36 s fixture; includes body-head fallback in baseline. OS scheduling and competing processes affect p95.".into(),
            "Joint-angle metric compares adjacent-segment interior angles (equivalent absolute flexion error), without phalanx twist. Geometric curl sums unsigned MCP/PIP/DIP bends using wrist->middle MCP palm direction; thumb sums wrist->CMC/proximal, MCP and IP bends. The base bend includes abduction, not exact signed sagittal flexion or fitter angle sum.".into(),
            "Wrist-relative tip errors subtract predicted and true wrists separately without fitting rotation or scale; absolute world tip errors remain primary.".into()],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quantiles_do_not_turn_missing_data_into_zero() {
        let empty = Quantiles::new(&[]);
        assert_eq!(empty.samples, 0);
        assert_eq!(empty.p50, None);
        assert_eq!(empty.p95, None);
        let q = Quantiles::new(&[4.0, 1.0, 2.0, 3.0]);
        assert_eq!(q.p50, Some(2.0));
        assert_eq!(q.p95, Some(4.0));
    }

    #[test]
    fn joint_angle_is_rotation_translation_and_scale_invariant() {
        let points = [Vec3::x(), Vec3::zeros(), Vec3::y()];
        let q = mocap_core::Quat::from_euler_angles(0.4, -0.2, 0.8);
        let transformed = points.map(|p| q * p * 2.0 + Vec3::new(1.0, 2.0, 3.0));
        assert!((angle(points).unwrap() - angle(transformed).unwrap()).abs() < 1e-12);
        assert!(angle([Vec3::zeros(); 3]).is_none());
        assert!(angle([Vec3::repeat(f64::NAN); 3]).is_none());
    }

    #[test]
    fn interior_angle_error_equals_flexion_error() {
        let bent = |flexion: f64| {
            [
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::zeros(),
                Vec3::new(flexion.sin(), -flexion.cos(), 0.0),
            ]
        };
        let a = angle(bent(20f64.to_radians())).unwrap();
        let b = angle(bent(50f64.to_radians())).unwrap();
        assert!(((a - b).abs().to_degrees() - 30.0).abs() < 1e-10);
    }

    #[test]
    fn curl_sums_mcp_pip_dip_and_requires_palm_and_entire_finger() {
        let mut p = [None; 21];
        p[0] = Some(Vec3::zeros());
        p[9] = Some(-Vec3::y() * 0.08);
        p[5] = Some(Vec3::new(-0.02, -0.08, 0.0));
        for (link, theta) in [0.3f64, 0.8, 1.0].into_iter().enumerate() {
            let direction = Vec3::new(0.0, -theta.cos(), -theta.sin());
            p[6 + link] = Some(p[5 + link].unwrap() + direction * 0.025);
        }
        assert!((finger_curl(&p, 1).unwrap() - 1.0).abs() < 1e-12);
        let q = mocap_core::Quat::from_euler_angles(0.4, -0.2, 0.8);
        let transformed = p.map(|p| p.map(|p| q * p * 2.0 + Vec3::new(1.0, 2.0, 3.0)));
        assert!((finger_curl(&transformed, 1).unwrap() - 1.0).abs() < 1e-12);
        p[8] = None;
        assert!(finger_curl(&p, 1).is_none());
        p[8] = transformed[8];
        p[9] = None;
        assert!(finger_curl(&p, 1).is_none());
    }

    #[test]
    fn absent_hands_are_missing_curls_not_zero_errors() {
        let mut samples = Samples::default();
        samples.record(
            &FusionOutput::default(),
            &truth_at(&Skeleton::default(), 2.0),
        );
        assert_eq!(samples.missing_curls, [[1; 5]; 2]);
        assert!(samples.curls.iter().flatten().all(Vec::is_empty));
    }

    #[test]
    fn wrist_relative_tip_error_removes_only_translation() {
        let truth = truth_at(&Skeleton::default(), 2.0);
        let hand = truth.details.as_ref().unwrap().hands[0];
        let shift = Vec3::new(0.1, -0.2, 0.3);
        let mut output = FusionOutput::default();
        output.hands[0] = Some(mocap_core::HandEstimate {
            side: HandSide::Left,
            points: hand.map(|p| Some(p + shift)),
            quality: mocap_core::TrackingQuality::Good,
            mode: mocap_core::TrackingMode::MultiView,
            time: truth.time,
            observation_age_s: 0.0,
        });
        let mut samples = Samples::default();
        samples.record(&output, &truth);
        assert!(
            samples.tips[0]
                .iter()
                .all(|e| (*e - shift.norm() * 1000.0).abs() < 1e-9)
        );
        assert!(samples.wrist_relative_tips[0].iter().all(|e| *e < 1e-9));
        output.hands[0].as_mut().unwrap().points[0] = None;
        let mut samples = Samples::default();
        samples.record(&output, &truth);
        assert_eq!(samples.tips[0].len(), 5);
        assert_eq!(samples.missing_wrist_relative_tips[0], 5);
    }

    #[test]
    fn direct_replay_accounts_for_each_available_and_missing_estimate() {
        let report = run(2, true, false, true, 2.0).expect("detail replay");
        assert!(report.evaluated_frames > 0);
        assert_eq!(report.head_sources[0], report.evaluated_frames);
        assert_eq!(report.missing_head_frames, 0);
        assert_eq!(
            report.head_rotation_error_deg.samples,
            report.evaluated_frames
        );
        for side in 0..2 {
            assert!(report.fingertip_position_error_mm[side].samples > 0);
            assert_eq!(
                report.fingertip_position_error_mm[side].samples
                    + report.missing_fingertip_samples[side],
                report.evaluated_frames * 5
            );
            assert_eq!(
                report.finger_joint_angle_error_deg[side].samples
                    + report.missing_joint_angle_samples[side],
                report.evaluated_frames * 10
            );
            assert_eq!(
                report.wrist_relative_fingertip_error_mm[side].samples
                    + report.missing_wrist_relative_fingertip_samples[side],
                report.evaluated_frames * 5
            );
            for finger in 0..5 {
                assert_eq!(
                    report.finger_curl_error_deg[side][finger].samples
                        + report.missing_curl_samples[side][finger],
                    report.evaluated_frames
                );
            }
        }
    }
}
