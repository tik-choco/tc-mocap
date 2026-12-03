//! Bounded, raw-observation checks in the received metric VR world.
//!
//! Space monitoring uses raw observations only. The explicitly low-confidence
//! monocular floor consumes fused feet; it never validates camera geometry.
//! Thresholds are design defaults, not tuned hardware measurements.

use std::collections::{BTreeMap, VecDeque};

use mocap_core::{
    CameraEpoch, CameraKey, CameraModel, HostTime, Joint, Mat3, Point3, Pose2DObservation, Pose3,
    Vec3, VrDevice, VrPoseSample,
};
use nalgebra::Vector2;
use serde::Serialize;

const STALE_S: f64 = 0.3;
const GAP_S: f64 = 0.08;
const MAX_FRAMES: usize = 120;
const MAX_VR: usize = 600;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum FloorState {
    Pending,
    Ready,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum FloorSource {
    Estimated,
    Manual,
    Board,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum FloorReason {
    NeedCamera,
    FeetNotVisible,
    Collecting,
    FeetMoving,
    UnevenFeet,
    Stale,
    InvalidGeometry,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub(super) struct FloorStatus {
    pub state: FloorState,
    pub source: Option<FloorSource>,
    /// The only position scalar exposed by this module's serialized status.
    pub height_m: Option<f64>,
    pub reason: Option<FloorReason>,
    pub samples: usize,
    pub low_confidence: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum MonitorState {
    Pending,
    Confirmed,
    RecalibrationRequired,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum MonitorReason {
    NeedCamera,
    LandmarksNotVisible,
    NeedVr,
    Stale,
    InvalidGeometry,
    Confirming,
    Disagreement,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub(super) struct MonitorStatus {
    pub state: MonitorState,
    pub reason: Option<MonitorReason>,
    pub residual_m: Option<f64>,
    pub median_px: Option<f64>,
    pub p95_px: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub(super) struct SpaceStatus {
    pub floor: FloorStatus,
    pub monitor: MonitorStatus,
}

struct CameraFrames {
    model: CameraModel,
    epoch: CameraEpoch,
    lag_s: f64,
    frames: VecDeque<Pose2DObservation>,
}

struct FootSample {
    time: f64,
    feet: [Vec3; 2],
}

struct FloorFusion {
    camera: CameraKey,
    sequence: u64,
    fusion: mocap_body_fusion::BodyFusion,
}

// A separate, transient fusion pass avoids the main fusion's assumed-floor
// initializer. Bootstrap its depth with HMD only, then admit actual sole pixels.
// These positions establish a weak floor, never camera/space consistency.
fn monocular_feet(
    cached: &mut Option<FloorFusion>,
    camera: &CameraFrames,
    time: f64,
    head: Pose3,
    head_offset: Vec3,
) -> Result<[Vec3; 2], GeometryError> {
    use mocap_body_fusion::{BodyFusion, FusionConfig};
    use mocap_core::{TrackingMode, TrackingQuality};
    let mut observation = camera.frames.back().ok_or(GeometryError::Missing)?.clone();
    let at = HostTime::from_secs_f64(time);
    observation.frame_time = at;
    if cached
        .as_ref()
        .is_none_or(|f| f.camera != observation.camera)
    {
        let mut fusion = BodyFusion::new(FusionConfig {
            head_joint_offset: head_offset,
            // Fusion currently has no "unknown floor" option. A plane above
            // the camera cannot intersect any downward sole ray; upward rays
            // are already rejected. This also disables per-sole floor priors.
            floor_y: camera.model.extrinsics.center().y + 1.0,
            ..Default::default()
        });
        fusion.set_camera_epoch(observation.camera, camera.model, 1.0, camera.epoch);
        fusion.push_vr(VrPoseSample {
            device: VrDevice::Head,
            pose: head,
            received_at: at,
        });
        let mut bootstrap = observation.clone();
        bootstrap
            .joints
            .retain(|j| matches!(j.joint, Joint::LeftEar | Joint::RightEar | Joint::Nose));
        fusion.push_observation(bootstrap);
        fusion.step(at);
        *cached = Some(FloorFusion {
            camera: observation.camera,
            sequence: observation.sequence,
            fusion,
        });
        return Err(GeometryError::Missing);
    }
    let f = cached.as_mut().ok_or(GeometryError::Missing)?;
    if f.sequence != observation.sequence {
        f.fusion.push_vr(VrPoseSample {
            device: VrDevice::Head,
            pose: head,
            received_at: at,
        });
        f.fusion.push_observation(observation.clone());
        f.sequence = observation.sequence;
    }
    let output = f.fusion.step(at);
    let point = |id: Joint| {
        let j = &output.joints[id.index()];
        (j.mode == TrackingMode::Monocular
            && j.quality != TrackingQuality::Lost
            && j.observation_time
                .is_some_and(|t| (0.0..=0.15).contains(&at.secs_since(t))))
        .then_some(j.position)
        .flatten()
        .filter(|p| p.iter().all(|v| v.is_finite()))
    };
    let foot = |heel, toe, tip| {
        let heel: Vec3 = point(heel)?;
        let toe: Vec3 = point(toe).or_else(|| point(tip))?;
        ((heel - toe).norm() <= 0.45).then_some(if heel.y < toe.y { heel } else { toe })
    };
    Ok([
        foot(Joint::LeftHeel, Joint::LeftBigToe, Joint::LeftFootTip)
            .ok_or(GeometryError::Missing)?,
        foot(Joint::RightHeel, Joint::RightBigToe, Joint::RightFootTip)
            .ok_or(GeometryError::Missing)?,
    ])
}

/// All coordinates remain transient and private. Recreate/reset after a solve,
/// recenter, person/model change, or a deliberate recalibration acknowledgement.
#[derive(Default)]
pub(super) struct SpaceGuard {
    cameras: BTreeMap<CameraKey, CameraFrames>,
    vr: [VecDeque<VrPoseSample>; 3],
    feet: VecDeque<FootSample>,
    estimated_floor: Option<FloorStatus>,
    manual_floor: Option<f64>,
    board_floor: Option<f64>,
    last_time: Option<f64>,
    good_since: Option<f64>,
    bad_since: Option<f64>,
    confirmed: bool,
    latched: bool,
    reprojections: VecDeque<(f64, [f64; 3])>,
    floor_fusion: Option<FloorFusion>,
    monocular_floor: bool,
}

impl SpaceGuard {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn remove_camera(&mut self, camera: CameraKey) {
        if self.cameras.remove(&camera).is_some() {
            self.estimated_floor = None;
            self.floor_fusion = None;
            self.clear_evidence();
        }
    }

    pub fn set_manual_floor(&mut self, height_m: Option<f64>) -> Result<(), &'static str> {
        validate_height(height_m)?;
        self.estimated_floor = None;
        self.feet.clear();
        self.manual_floor = height_m;
        Ok(())
    }

    pub fn set_board_floor(&mut self, height_m: Option<f64>) -> Result<(), &'static str> {
        validate_height(height_m)?;
        self.estimated_floor = None;
        self.feet.clear();
        self.board_floor = height_m;
        Ok(())
    }

    /// `lag_s` has the solver's sign: VR receive time = frame time + lag.
    /// Call only with installed, calibrated camera models in the VR world.
    pub fn observation(&mut self, observation: &Pose2DObservation, model: CameraModel, lag_s: f64) {
        if !lag_s.is_finite()
            || lag_s.abs() > 0.2
            || observation.intrinsics_revision != model.intrinsics.revision
            || observation.image_size != model.intrinsics.size
            || !(0..=30_000_000).contains(&observation.frame_time_uncertainty_ns)
            || !model.intrinsics.fx.is_finite()
            || !model.intrinsics.fy.is_finite()
            || model.intrinsics.fx <= 0.0
            || model.intrinsics.fy <= 0.0
        {
            return;
        }
        if !self.cameras.contains_key(&observation.camera) && self.cameras.len() >= 4 {
            return;
        }
        let changed = self.cameras.get(&observation.camera).is_some_and(|c| {
            c.model != model
                || c.epoch != observation.epoch
                || c.lag_s != lag_s
                || c.frames
                    .back()
                    .is_some_and(|f| f.model_id != observation.model_id)
        });
        if changed {
            self.cameras.remove(&observation.camera);
            self.estimated_floor = None;
            self.floor_fusion = None;
            self.clear_evidence();
        }
        let camera = self
            .cameras
            .entry(observation.camera)
            .or_insert_with(|| CameraFrames {
                model,
                epoch: observation.epoch,
                lag_s,
                frames: VecDeque::new(),
            });
        if camera.frames.back().is_some_and(|f| {
            observation.frame_time <= f.frame_time || observation.sequence <= f.sequence
        }) {
            return;
        }
        camera.frames.push_back(observation.clone());
        while camera.frames.len() > MAX_FRAMES {
            camera.frames.pop_front();
        }
    }

    pub fn vr(&mut self, sample: &VrPoseSample) {
        if sample
            .pose
            .position
            .iter()
            .any(|x| !x.is_finite() || x.abs() > 100.0)
            || sample.pose.rotation.coords.iter().any(|x| !x.is_finite())
            || (sample.pose.rotation.norm() - 1.0).abs() > 1e-6
        {
            return;
        }
        let history = &mut self.vr[device_index(sample.device)];
        if history
            .back()
            .is_some_and(|p| sample.received_at <= p.received_at)
        {
            return;
        }
        history.push_back(*sample);
        while history.len() > MAX_VR {
            history.pop_front();
        }
    }

    pub fn update(&mut self, now: HostTime, offsets: [Vec3; 3]) -> SpaceStatus {
        let now = now.as_secs_f64();
        let cameras: Vec<_> = self
            .cameras
            .values()
            .filter(|c| {
                c.frames.back().is_some_and(|f| {
                    fresh(now, f.received_at.as_secs_f64())
                        && fresh(now, f.frame_time.as_secs_f64() + c.lag_s)
                })
            })
            .collect();
        if cameras.is_empty() {
            let stale = !self.cameras.is_empty();
            self.clear_evidence();
            return self.pending(
                if stale {
                    FloorReason::Stale
                } else {
                    FloorReason::NeedCamera
                },
                if stale {
                    MonitorReason::Stale
                } else {
                    MonitorReason::NeedCamera
                },
            );
        }
        // Interpolate every raw stream to the same corrected time. No fused
        // joint, single-view depth, or VR point participates in triangulation.
        let time = cameras
            .iter()
            .map(|c| c.frames.back().unwrap().frame_time.as_secs_f64() + c.lag_s)
            .min_by(f64::total_cmp)
            .unwrap();
        if !fresh(now, time) {
            self.clear_evidence();
            return self.pending(FloorReason::Stale, MonitorReason::Stale);
        }
        let single = cameras.len() == 1;
        let duplicate = self.last_time.is_some_and(|last| time <= last);
        let reprojection = single.then(|| self.reprojection(cameras[0], time, offsets));
        let points: [Result<Vec3, GeometryError>; 3] =
            std::array::from_fn(|d| reconstruct(&cameras, time, Landmark::Device(d)));
        let feet: Option<Result<[Vec3; 2], GeometryError>> = if self
            .estimated_floor
            .as_ref()
            .is_none_or(|f| f.low_confidence && !single)
            && self.manual_floor.is_none()
            && self.board_floor.is_none()
        {
            Some((|| {
                if single {
                    // Visibility and a fresh HMD anchor are mandatory. Held or
                    // inferred feet cannot bootstrap a floor from a prior.
                    for (heel, toe, tip) in [
                        (Joint::LeftHeel, Joint::LeftBigToe, Joint::LeftFootTip),
                        (Joint::RightHeel, Joint::RightBigToe, Joint::RightFootTip),
                    ] {
                        pixel_at(cameras[0], time, Landmark::Joint(heel))
                            .ok_or(GeometryError::Missing)?;
                        pixel_at(cameras[0], time, Landmark::Joint(toe))
                            .or_else(|| pixel_at(cameras[0], time, Landmark::Joint(tip)))
                            .ok_or(GeometryError::Missing)?;
                    }
                    let head = vr_at(&self.vr[0], time).ok_or(GeometryError::Missing)?;
                    let feet =
                        monocular_feet(&mut self.floor_fusion, cameras[0], time, head, offsets[0])?;
                    let height = head.position.y - (feet[0].y + feet[1].y) * 0.5;
                    if !(0.8..=2.5).contains(&height) {
                        return Err(GeometryError::Invalid);
                    }
                    return Ok(feet);
                }
                Ok([
                    reconstruct_foot(&cameras, time, true)?,
                    reconstruct_foot(&cameras, time, false)?,
                ])
            })())
        } else {
            None
        };
        drop(cameras);
        if single != self.monocular_floor {
            self.feet.clear();
            self.monocular_floor = single;
        }
        if !duplicate {
            // A gap cannot count as sustained agreement or standing still.
            if self.last_time.is_some_and(|last| time - last > STALE_S) {
                self.clear_evidence();
            }
            self.last_time = Some(time);
        }
        let floor = match feet {
            Some(Ok(feet)) => {
                if !duplicate {
                    self.feet.push_back(FootSample { time, feet });
                }
                while self.feet.len() > MAX_FRAMES {
                    self.feet.pop_front();
                }
                while self.feet.front().is_some_and(|s| time - s.time > 3.0) {
                    self.feet.pop_front();
                }
                let mut estimate = self.estimate_floor();
                estimate.low_confidence = single;
                if estimate.state == FloorState::Ready {
                    self.estimated_floor = Some(estimate.clone());
                    self.feet.clear();
                }
                estimate
            }
            Some(Err(error)) => {
                self.feet.clear();
                floor_pending(
                    match error {
                        GeometryError::Missing => FloorReason::FeetNotVisible,
                        GeometryError::Invalid => FloorReason::InvalidGeometry,
                    },
                    0,
                )
            }
            None => floor_pending(FloorReason::Collecting, 0),
        };
        let monitor = if let Some(result) = reprojection {
            self.compare_reprojection(time, result, duplicate)
        } else if offsets.iter().any(|v| v.iter().any(|x| !x.is_finite())) {
            self.monitor_pending(MonitorReason::InvalidGeometry)
        } else if let Some(error) = points.iter().find_map(|p| p.as_ref().err()) {
            self.monitor_pending(match error {
                GeometryError::Missing => MonitorReason::LandmarksNotVisible,
                GeometryError::Invalid => MonitorReason::InvalidGeometry,
            })
        } else {
            let mut residual: f64 = 0.0;
            let mut valid = true;
            for d in 0..3 {
                if let Some(pose) = vr_at(&self.vr[d], time) {
                    let target = pose.position + pose.rotation * offsets[d];
                    residual = residual.max((points[d].as_ref().unwrap() - target).norm());
                } else {
                    valid = false;
                }
            }
            if valid {
                self.compare(time, residual, duplicate)
            } else {
                self.monitor_pending(MonitorReason::NeedVr)
            }
        };
        SpaceStatus {
            floor: self.override_floor(floor),
            monitor,
        }
    }

    fn clear_evidence(&mut self) {
        self.feet.clear();
        self.floor_fusion = None;
        self.last_time = None;
        self.good_since = None;
        self.bad_since = None;
        self.confirmed = false;
        self.reprojections.clear();
    }

    fn pending(&mut self, floor: FloorReason, monitor: MonitorReason) -> SpaceStatus {
        SpaceStatus {
            floor: self.override_floor(floor_pending(floor, 0)),
            monitor: self.monitor_pending(monitor),
        }
    }

    fn override_floor(&self, pending: FloorStatus) -> FloorStatus {
        let supplied = self
            .manual_floor
            .map(|h| (h, FloorSource::Manual))
            .or_else(|| self.board_floor.map(|h| (h, FloorSource::Board)));
        supplied.map_or_else(
            || self.estimated_floor.clone().unwrap_or(pending),
            |(h, source)| FloorStatus {
                state: FloorState::Ready,
                source: Some(source),
                height_m: Some(h),
                reason: None,
                samples: 0,
                low_confidence: false,
            },
        )
    }

    fn estimate_floor(&self) -> FloorStatus {
        let count = self.feet.len();
        if count < 20 || self.feet.back().unwrap().time - self.feet.front().unwrap().time < 2.0 {
            return floor_pending(FloorReason::Collecting, count);
        }
        let mut low = [0.0; 2];
        for (side, value) in low.iter_mut().enumerate() {
            let heights: Vec<_> = self.feet.iter().map(|s| s.feet[side].y).collect();
            *value = percentile(heights.clone(), 0.1);
            if percentile(heights, 0.9) - *value > 0.04 {
                return floor_pending(FloorReason::FeetMoving, count);
            }
            // A stationary window, including horizontal motion, is required;
            // walking, a lifted foot, or a single low outlier cannot establish it.
            let origins = Vec3::new(
                percentile(self.feet.iter().map(|s| s.feet[side].x).collect(), 0.5),
                percentile(self.feet.iter().map(|s| s.feet[side].y).collect(), 0.5),
                percentile(self.feet.iter().map(|s| s.feet[side].z).collect(), 0.5),
            );
            if percentile(
                self.feet
                    .iter()
                    .map(|s| (s.feet[side] - origins).norm())
                    .collect(),
                0.9,
            ) > 0.08
            {
                return floor_pending(FloorReason::FeetMoving, count);
            }
        }
        if (low[0] - low[1]).abs() > 0.05 {
            return floor_pending(FloorReason::UnevenFeet, count);
        }
        FloorStatus {
            state: FloorState::Ready,
            source: Some(FloorSource::Estimated),
            height_m: Some((low[0] + low[1]) * 0.5),
            reason: None,
            samples: count,
            low_confidence: false,
        }
    }

    fn monitor_pending(&mut self, reason: MonitorReason) -> MonitorStatus {
        self.good_since = None;
        self.bad_since = None;
        self.confirmed = false;
        self.reprojections.clear();
        MonitorStatus {
            state: if self.latched {
                MonitorState::RecalibrationRequired
            } else {
                MonitorState::Pending
            },
            reason: Some(if self.latched {
                MonitorReason::Disagreement
            } else {
                reason
            }),
            residual_m: None,
            median_px: None,
            p95_px: None,
        }
    }

    fn compare(&mut self, time: f64, residual: f64, duplicate: bool) -> MonitorStatus {
        self.compare_thresholds(time, residual, duplicate, 0.08, 0.15)
    }

    fn compare_thresholds(
        &mut self,
        time: f64,
        residual: f64,
        duplicate: bool,
        good: f64,
        bad: f64,
    ) -> MonitorStatus {
        if !duplicate {
            if residual <= good {
                self.bad_since = None;
                let start = *self.good_since.get_or_insert(time);
                self.confirmed |= time - start >= 1.0;
            } else if residual >= bad {
                self.good_since = None;
                self.confirmed = false;
                let start = *self.bad_since.get_or_insert(time);
                self.latched |= time - start >= 1.0;
            } else {
                // Deadband retains established agreement, but cannot accumulate
                // either timer. Startup cannot pass on ambiguous evidence.
                self.good_since = None;
                self.bad_since = None;
            }
        }
        let state = if self.latched {
            MonitorState::RecalibrationRequired
        } else if self.confirmed {
            MonitorState::Confirmed
        } else {
            MonitorState::Pending
        };
        MonitorStatus {
            state,
            reason: if self.latched || residual >= bad {
                Some(MonitorReason::Disagreement)
            } else if state == MonitorState::Pending {
                Some(MonitorReason::Confirming)
            } else {
                None
            },
            residual_m: Some(residual),
            median_px: None,
            p95_px: None,
        }
    }

    fn reprojection(
        &self,
        camera: &CameraFrames,
        time: f64,
        offsets: [Vec3; 3],
    ) -> Result<[f64; 3], MonitorReason> {
        let mut residuals = [0.0; 3];
        for d in 0..3 {
            let pixel = pixel_at(camera, time, Landmark::Device(d))
                .ok_or(MonitorReason::LandmarksNotVisible)?;
            let pose = vr_at(&self.vr[d], time).ok_or(MonitorReason::NeedVr)?;
            if offsets[d].iter().any(|x| !x.is_finite()) {
                return Err(MonitorReason::InvalidGeometry);
            }
            let target = Point3::from(pose.position + pose.rotation * offsets[d]);
            let projected = camera
                .model
                .project(&target)
                .ok_or(MonitorReason::InvalidGeometry)?;
            residuals[d] =
                (projected - pixel).norm() * 720.0 / f64::from(camera.model.intrinsics.size.height);
            if !residuals[d].is_finite() {
                return Err(MonitorReason::InvalidGeometry);
            }
        }
        Ok(residuals)
    }

    fn compare_reprojection(
        &mut self,
        time: f64,
        result: Result<[f64; 3], MonitorReason>,
        duplicate: bool,
    ) -> MonitorStatus {
        let residuals = match result {
            Ok(r) => r,
            Err(reason) => return self.monitor_pending(reason),
        };
        if !duplicate {
            self.reprojections.push_back((time, residuals));
        }
        while self
            .reprojections
            .front()
            .is_some_and(|(t, _)| time - t > 0.6 + 1e-7)
            || self.reprojections.len() > MAX_FRAMES
        {
            self.reprojections.pop_front();
        }
        if self.reprojections.len() < 6
            || self
                .reprojections
                .front()
                .is_none_or(|(t, _)| time - t < 0.5 - 1e-7)
        {
            // Keep the window while waiting; monitor_pending clears it.
            self.good_since = None;
            self.bad_since = None;
            return MonitorStatus {
                state: if self.latched {
                    MonitorState::RecalibrationRequired
                } else {
                    MonitorState::Pending
                },
                reason: Some(if self.latched {
                    MonitorReason::Disagreement
                } else {
                    MonitorReason::Confirming
                }),
                residual_m: None,
                median_px: None,
                p95_px: None,
            };
        }
        let values: Vec<_> = self.reprojections.iter().flat_map(|(_, r)| *r).collect();
        let median = percentile(values.clone(), 0.5);
        let p95 = percentile(values, 0.95);
        let mut status =
            self.compare_thresholds(time, (median / 6.0).max(p95 / 18.0), duplicate, 1.0, 2.0);
        status.residual_m = None;
        status.median_px = Some(median);
        status.p95_px = Some(p95);
        status
    }
}

fn validate_height(height: Option<f64>) -> Result<(), &'static str> {
    if height.is_some_and(|h| !h.is_finite() || h.abs() > 100.0) {
        Err("floor height must be finite and within 100 metres of the VR origin")
    } else {
        Ok(())
    }
}

fn fresh(now: f64, time: f64) -> bool {
    (0.0..=STALE_S).contains(&(now - time))
}

fn floor_pending(reason: FloorReason, samples: usize) -> FloorStatus {
    FloorStatus {
        state: FloorState::Pending,
        source: None,
        height_m: None,
        reason: Some(reason),
        samples,
        low_confidence: false,
    }
}

fn percentile(mut values: Vec<f64>, fraction: f64) -> f64 {
    values.sort_by(f64::total_cmp);
    values[((values.len() - 1) as f64 * fraction).round() as usize]
}

pub(super) fn accuracy(
    output: &mocap_body_fusion::FusionOutput,
    cameras: usize,
) -> serde_json::Value {
    use mocap_body_fusion::RegionCoverage;
    use mocap_core::{TrackingMode, TrackingQuality};
    let stats = &output.stats;
    let torso = stats.coverage[0];
    let multiview = stats.measured_multiview_joints;
    let other = stats.measured_monocular_joints + stats.inferred_joints + stats.held_joints;
    let level = if cameras == 0 {
        "none"
    } else if cameras == 1 || multiview <= other {
        "low"
    } else if cameras >= 3 {
        "high"
    } else if torso.multiview == 4 {
        "medium"
    } else {
        "low"
    };
    let region = |r: RegionCoverage| {
        if r.lost > 0 || r.multiview + r.monocular + r.inferred + r.held == 0 {
            "lost"
        } else if r.held > 0 {
            "held"
        } else if r.inferred > 0 {
            "inferred"
        } else {
            "measured"
        }
    };
    let mut head = RegionCoverage::default();
    for id in [Joint::Nose, Joint::LeftEar, Joint::RightEar] {
        let j = &output.joints[id.index()];
        if j.position.is_none() || j.quality == TrackingQuality::Lost {
            continue;
        }
        match j.mode {
            TrackingMode::MultiView => head.multiview += 1,
            TrackingMode::Monocular => head.monocular += 1,
            TrackingMode::Inferred => head.inferred += 1,
            TrackingMode::Predicted => head.held += 1,
        }
    }
    serde_json::json!({"level":level,"cameras":cameras,
        "multiview_joints":multiview,"monocular_joints":stats.measured_monocular_joints,"inferred_joints":stats.inferred_joints,
        "regions":{"head":region(head),"torso":region(torso),"left_arm":region(stats.coverage[1]),"right_arm":region(stats.coverage[2]),"left_leg":region(stats.coverage[3]),"right_leg":region(stats.coverage[4])}})
}

fn device_index(device: VrDevice) -> usize {
    match device {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}

fn vr_at(history: &VecDeque<VrPoseSample>, time: f64) -> Option<Pose3> {
    for index in 0..history.len() {
        let a = history[index];
        let ta = a.received_at.as_secs_f64();
        if (ta - time).abs() < 1e-7 {
            return Some(a.pose);
        }
        if ta > time {
            return None;
        }
        let Some(b) = history.get(index + 1) else {
            break;
        };
        let tb = b.received_at.as_secs_f64();
        if (tb - time).abs() < 1e-7 {
            return Some(b.pose);
        }
        if time > tb {
            continue;
        }
        if tb - ta > GAP_S {
            return None;
        }
        let alpha = (time - ta) / (tb - ta);
        return Some(Pose3 {
            position: a.pose.position.lerp(&b.pose.position, alpha),
            rotation: a.pose.rotation.slerp(&b.pose.rotation, alpha),
        });
    }
    None
}

#[derive(Clone, Copy)]
enum Landmark {
    Device(usize),
    Joint(Joint),
}

fn pixel(frame: &Pose2DObservation, landmark: Landmark) -> Option<Vector2<f64>> {
    let joint = |joint| {
        let p = frame.joint(joint)?;
        (p.score.is_finite()
            && p.score >= 0.5
            && p.u.is_finite()
            && p.v.is_finite()
            && p.u >= 0.0
            && p.v >= 0.0
            && p.u < frame.image_size.width as f32
            && p.v < frame.image_size.height as f32
            && p.visibility.is_none_or(|v| v.is_finite() && v >= 0.5))
        .then_some(Vector2::new(f64::from(p.u), f64::from(p.v)))
    };
    match landmark {
        Landmark::Device(0) => Some((joint(Joint::LeftEar)? + joint(Joint::RightEar)?) * 0.5),
        Landmark::Device(1) => joint(Joint::LeftWrist),
        Landmark::Device(2) => joint(Joint::RightWrist),
        Landmark::Joint(j) => joint(j),
        _ => None,
    }
}

fn pixel_at(camera: &CameraFrames, time: f64, landmark: Landmark) -> Option<Vector2<f64>> {
    let time = time - camera.lag_s;
    for index in 0..camera.frames.len() {
        let a = &camera.frames[index];
        let ta = a.frame_time.as_secs_f64();
        if (time - ta).abs() < 1e-7 {
            return pixel(a, landmark);
        }
        if ta > time {
            return None;
        }
        let Some(b) = camera.frames.get(index + 1) else {
            break;
        };
        let tb = b.frame_time.as_secs_f64();
        if (tb - time).abs() < 1e-7 {
            return pixel(b, landmark);
        }
        if time > tb {
            continue;
        }
        if tb - ta > GAP_S {
            return None;
        }
        return Some(pixel(a, landmark)?.lerp(&pixel(b, landmark)?, (time - ta) / (tb - ta)));
    }
    None
}

#[derive(Debug, Clone, Copy)]
enum GeometryError {
    Missing,
    Invalid,
}

fn reconstruct_foot(
    cameras: &[&CameraFrames],
    time: f64,
    left: bool,
) -> Result<Vec3, GeometryError> {
    let joints = if left {
        [Joint::LeftHeel, Joint::LeftBigToe, Joint::LeftFootTip]
    } else {
        [Joint::RightHeel, Joint::RightBigToe, Joint::RightFootTip]
    };
    let points: Vec<_> = joints
        .into_iter()
        .filter_map(|j| reconstruct(cameras, time, Landmark::Joint(j)).ok())
        .collect();
    // Require a heel AND an independently visible toe landmark; ankles are not
    // ground points and are never silently substituted.
    let heel = reconstruct(cameras, time, Landmark::Joint(joints[0]))?;
    if points.len() < 2 {
        return Err(GeometryError::Missing);
    }
    let point = points
        .into_iter()
        .min_by(|a, b| a.y.total_cmp(&b.y))
        .unwrap();
    if (point - heel).norm() > 0.5 {
        return Err(GeometryError::Invalid);
    }
    Ok(point)
}

fn reconstruct(
    cameras: &[&CameraFrames],
    time: f64,
    landmark: Landmark,
) -> Result<Vec3, GeometryError> {
    let views: Vec<_> = cameras
        .iter()
        .filter_map(|c| {
            let pixel = pixel_at(c, time, landmark)?;
            Some((
                c.model,
                pixel,
                c.model.extrinsics.center().coords,
                c.model.pixel_ray_world(pixel.x, pixel.y),
            ))
        })
        .collect();
    if views.len() < 2 {
        return Err(GeometryError::Missing);
    }
    let mut a = Mat3::zeros();
    let mut b = Vec3::zeros();
    let mut angle: f64 = 0.0;
    for (i, (_, _, center, ray)) in views.iter().enumerate() {
        if ray.iter().chain(center.iter()).any(|v| !v.is_finite()) {
            return Err(GeometryError::Invalid);
        }
        for other in views.iter().skip(i + 1) {
            angle = angle.max(ray.cross(&other.3).norm());
        }
        let projector = Mat3::identity() - ray * ray.transpose();
        a += projector;
        b += projector * center;
    }
    if angle < 10_f64.to_radians().sin() {
        return Err(GeometryError::Invalid);
    }
    let point = a.lu().solve(&b).ok_or(GeometryError::Invalid)?;
    if point.iter().any(|x| !x.is_finite() || x.abs() > 100.0) {
        return Err(GeometryError::Invalid);
    }
    for (model, pixel, center, ray) in &views {
        if (point - center).dot(ray) <= 0.0 {
            return Err(GeometryError::Invalid);
        }
        let projected = model
            .project(&Point3::from(point))
            .ok_or(GeometryError::Invalid)?;
        let limit = 12.0 * f64::from(model.intrinsics.size.height) / 720.0;
        if (projected - pixel).norm() > limit {
            return Err(GeometryError::Invalid);
        }
    }
    Ok(point)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{
        DeviceId, Distortion, Extrinsics, ImageSize, Intrinsics, Observation2D, Quat, TimestampKind,
    };

    fn camera(index: u32) -> (CameraKey, CameraModel) {
        let size = ImageSize {
            width: 1280,
            height: 720,
        };
        (
            CameraKey {
                device: DeviceId::LOCAL,
                index,
            },
            CameraModel {
                intrinsics: Intrinsics {
                    size,
                    fx: 600.0,
                    fy: 600.0,
                    cx: 640.0,
                    cy: 360.0,
                    distortion: Distortion::default(),
                    revision: 1,
                },
                extrinsics: Extrinsics {
                    rotation: Quat::identity(),
                    translation: Vec3::new(if index == 0 { 1.0 } else { -1.0 }, -0.8, 4.0),
                },
            },
        )
    }

    fn joints(time: f64) -> Vec<(Joint, Vec3)> {
        let shift = 0.15 * time.sin();
        vec![
            (Joint::LeftEar, Vec3::new(-0.07 + shift, 1.7, 0.0)),
            (Joint::RightEar, Vec3::new(0.07 + shift, 1.7, 0.0)),
            (Joint::LeftWrist, Vec3::new(-0.5, 1.2 + shift, 0.0)),
            (Joint::RightWrist, Vec3::new(0.5, 1.2, shift)),
            (Joint::LeftHeel, Vec3::new(-0.15, -0.32, 0.0)),
            (Joint::LeftBigToe, Vec3::new(-0.15, -0.33, 0.2)),
            (Joint::RightHeel, Vec3::new(0.15, -0.32, 0.0)),
            (Joint::RightBigToe, Vec3::new(0.15, -0.33, 0.2)),
        ]
    }

    fn observation(index: u32, time: f64, points: &[(Joint, Vec3)]) -> Pose2DObservation {
        let (key, model) = camera(index);
        Pose2DObservation {
            details: Vec::new(),
            camera: key,
            epoch: CameraEpoch(1),
            sequence: (time * 1000.0).round() as u64,
            model_id: "synthetic".into(),
            intrinsics_revision: 1,
            image_size: model.intrinsics.size,
            frame_time: HostTime::from_secs_f64(time),
            frame_time_uncertainty_ns: 1_000_000,
            timestamp_kind: TimestampKind::Sensor,
            received_at: HostTime::from_secs_f64(time),
            joints: points
                .iter()
                .map(|(joint, p)| {
                    let uv = model.project(&Point3::from(*p)).unwrap();
                    Observation2D {
                        joint: *joint,
                        u: uv.x as f32,
                        v: uv.y as f32,
                        score: 0.9,
                        visibility: None,
                    }
                })
                .collect(),
        }
    }

    fn feed(
        guard: &mut SpaceGuard,
        time: f64,
        disagreement: Vec3,
        lag: f64,
        offset: Vec3,
    ) -> SpaceStatus {
        let points = joints(time + lag);
        for index in 0..2 {
            guard.observation(&observation(index, time, &points), camera(index).1, lag);
        }
        let rotation = Quat::from_euler_angles(0.0, 0.7, 0.0);
        for (device, point) in [
            (VrDevice::Head, (points[0].1 + points[1].1) * 0.5),
            (VrDevice::LeftWrist, points[2].1),
            (VrDevice::RightWrist, points[3].1),
        ] {
            guard.vr(&VrPoseSample {
                device,
                pose: Pose3 {
                    position: point - rotation * offset + disagreement,
                    rotation,
                },
                received_at: HostTime::from_secs_f64(time + lag),
            });
        }
        guard.update(HostTime::from_secs_f64(time + lag + 0.01), [offset; 3])
    }

    #[test]
    fn single_camera_confirms_with_lag_offsets_and_latches_recenter() {
        let mut guard = SpaceGuard::default();
        let offset = Vec3::new(0.02, -0.04, 0.06);
        let mut status = guard.update(HostTime(0), [offset; 3]);
        for tick in 0..=80 {
            let time = 1.0 + tick as f64 * 0.1;
            let points = joints(time);
            let shift = if tick > 40 {
                Vec3::new(0.5, 0.0, 0.0)
            } else {
                Vec3::zeros()
            };
            let rotation = Quat::from_euler_angles(0.0, 0.7, 0.0);
            for (device, point) in [
                (VrDevice::Head, (points[0].1 + points[1].1) * 0.5),
                (VrDevice::LeftWrist, points[2].1),
                (VrDevice::RightWrist, points[3].1),
            ] {
                guard.vr(&VrPoseSample {
                    device,
                    pose: Pose3 {
                        position: point - rotation * offset + shift,
                        rotation,
                    },
                    received_at: HostTime::from_secs_f64(time),
                });
            }
            let mut frame = observation(0, time, &points);
            frame.frame_time = HostTime::from_secs_f64(time - 0.05);
            guard.observation(&frame, camera(0).1, 0.05);
            status = guard.update(HostTime::from_secs_f64(time + 0.01), [offset; 3]);
            if tick == 35 {
                assert_eq!(
                    status.monitor.state,
                    MonitorState::Confirmed,
                    "{:?}",
                    status.monitor
                );
                assert!(status.monitor.p95_px.unwrap() < 0.001);
                assert_eq!(status.monitor.residual_m, None);
                assert_eq!(status.floor.state, FloorState::Ready, "{:?}", status.floor);
                assert!(status.floor.low_confidence);
                assert!(
                    status.floor.height_m.unwrap() < -0.15,
                    "floor must not reuse default zero"
                );
            }
        }
        assert_eq!(status.monitor.state, MonitorState::RecalibrationRequired);
        guard.set_manual_floor(Some(-0.25)).unwrap();
        status = guard.update(HostTime::from_secs_f64(9.02), [offset; 3]);
        assert_eq!(status.floor.source, Some(FloorSource::Manual));
        assert!(!status.floor.low_confidence);
        assert_eq!(status.monitor.state, MonitorState::RecalibrationRequired);
    }

    #[test]
    fn accuracy_uses_current_coverage_and_does_not_promote_inference() {
        use mocap_body_fusion::RegionCoverage;
        let mut output = mocap_body_fusion::FusionOutput::default();
        assert_eq!(accuracy(&output, 0)["level"], "none");
        assert_eq!(accuracy(&output, 1)["level"], "low");
        output.stats.measured_multiview_joints = 12;
        output.stats.measured_monocular_joints = 2;
        output.stats.inferred_joints = 4;
        output.stats.coverage[0] = RegionCoverage {
            multiview: 4,
            views: 2,
            ..Default::default()
        };
        output.stats.coverage[1] = RegionCoverage {
            multiview: 2,
            inferred: 1,
            ..Default::default()
        };
        output.stats.coverage[2] = RegionCoverage {
            multiview: 2,
            held: 1,
            ..Default::default()
        };
        output.stats.coverage[3] = RegionCoverage {
            multiview: 2,
            lost: 1,
            ..Default::default()
        };
        let status = accuracy(&output, 2);
        assert_eq!(status["level"], "medium");
        assert_eq!(status["regions"]["torso"], "measured");
        assert_eq!(status["regions"]["left_arm"], "inferred");
        assert_eq!(status["regions"]["right_arm"], "held");
        assert_eq!(status["regions"]["left_leg"], "lost");
        assert_eq!(accuracy(&output, 3)["level"], "high");
        output.stats.inferred_joints = 14;
        assert_eq!(accuracy(&output, 4)["level"], "low");
    }

    #[test]
    fn raw_multiview_standing_establishes_robust_floor_in_vr_y() {
        let mut guard = SpaceGuard::default();
        let mut status = feed(&mut guard, 1.0, Vec3::zeros(), 0.0, Vec3::zeros());
        assert_eq!(status.floor.reason, Some(FloorReason::Collecting));
        assert_eq!(status.monitor.state, MonitorState::Pending);
        for i in 1..=30 {
            status = feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        assert_eq!(status.floor.state, FloorState::Ready);
        assert_eq!(status.floor.source, Some(FloorSource::Estimated));
        assert!((status.floor.height_m.unwrap() + 0.33).abs() < 1e-5);
        assert_eq!(status.monitor.state, MonitorState::Confirmed);
    }

    #[test]
    fn floor_requires_both_feet_and_stable_window() {
        let mut guard = SpaceGuard::default();
        let points = joints(1.0);
        guard.observation(&observation(0, 1.0, &points), camera(0).1, 0.0);
        let status = guard.update(HostTime::from_secs_f64(1.01), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.reason, Some(FloorReason::FeetNotVisible));
        assert_eq!(status.monitor.state, MonitorState::Pending);
        for i in 1..=30 {
            let time = 1.0 + i as f64 * 0.1;
            let mut points = joints(time);
            points.retain(|(j, _)| *j != Joint::RightHeel);
            for index in 0..2 {
                guard.observation(&observation(index, time, &points), camera(index).1, 0.0);
            }
            let status = guard.update(HostTime::from_secs_f64(time + 0.01), [Vec3::zeros(); 3]);
            assert_eq!(status.floor.reason, Some(FloorReason::FeetNotVisible));
        }
        // Deliberate vertical foot motion never becomes a floor.
        for i in 1..=40 {
            let time = 5.0 + i as f64 * 0.1;
            let mut points = joints(time);
            for (joint, p) in &mut points {
                if matches!(joint, Joint::RightHeel | Joint::RightBigToe) {
                    p.y += 0.1 * (i as f64).sin();
                }
            }
            for index in 0..2 {
                guard.observation(&observation(index, time, &points), camera(index).1, 0.0);
            }
            let status = guard.update(HostTime::from_secs_f64(time + 0.01), [Vec3::zeros(); 3]);
            assert_ne!(status.floor.state, FloorState::Ready);
        }
    }

    #[test]
    fn unequal_feet_and_degenerate_geometry_fail_explicitly() {
        let mut guard = SpaceGuard::default();
        let mut status = guard.update(HostTime(0), [Vec3::zeros(); 3]);
        for i in 0..=30 {
            let time = 1.0 + i as f64 * 0.1;
            let mut points = joints(time);
            for (joint, p) in &mut points {
                if matches!(joint, Joint::RightHeel | Joint::RightBigToe) {
                    p.y += 0.15;
                }
            }
            for index in 0..2 {
                guard.observation(&observation(index, time, &points), camera(index).1, 0.0);
            }
            status = guard.update(HostTime::from_secs_f64(time + 0.01), [Vec3::zeros(); 3]);
        }
        assert_eq!(status.floor.reason, Some(FloorReason::UnevenFeet));
        let mut guard = SpaceGuard::default();
        let points = joints(1.0);
        let first = observation(0, 1.0, &points);
        let mut second = first.clone();
        second.camera.index = 1;
        guard.observation(&first, camera(0).1, 0.0);
        guard.observation(&second, camera(0).1, 0.0);
        let status = guard.update(HostTime::from_secs_f64(1.01), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.reason, Some(FloorReason::InvalidGeometry));
        assert_eq!(status.monitor.reason, Some(MonitorReason::InvalidGeometry));
    }

    #[test]
    fn manual_and_board_floor_override_estimation_but_never_monitor() {
        let mut guard = SpaceGuard::default();
        assert!(guard.set_manual_floor(Some(f64::NAN)).is_err());
        guard.set_board_floor(Some(-0.4)).unwrap();
        guard.set_manual_floor(Some(-0.5)).unwrap();
        let status = guard.update(HostTime(0), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.source, Some(FloorSource::Manual));
        assert_eq!(status.floor.height_m, Some(-0.5));
        assert_eq!(status.monitor.state, MonitorState::Pending);
        guard.set_manual_floor(None).unwrap();
        assert_eq!(
            guard.update(HostTime(0), [Vec3::zeros(); 3]).floor.source,
            Some(FloorSource::Board)
        );
        guard.reset();
        assert_eq!(
            guard.update(HostTime(0), [Vec3::zeros(); 3]).floor.state,
            FloorState::Pending
        );
    }

    #[test]
    fn persistent_disagreement_latches_and_cannot_self_clear() {
        let mut guard = SpaceGuard::default();
        for i in 0..=15 {
            feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        let status = feed(
            &mut guard,
            2.6,
            Vec3::new(0.3, 0.0, 0.0),
            0.0,
            Vec3::zeros(),
        );
        assert_eq!(status.monitor.state, MonitorState::Pending);
        for i in 1..=15 {
            feed(
                &mut guard,
                2.6 + i as f64 * 0.1,
                Vec3::new(0.3, 0.0, 0.0),
                0.0,
                Vec3::zeros(),
            );
        }
        let status = feed(&mut guard, 4.2, Vec3::zeros(), 0.0, Vec3::zeros());
        assert_eq!(status.monitor.state, MonitorState::RecalibrationRequired);
        let status = guard.update(HostTime::from_secs_f64(6.0), [Vec3::zeros(); 3]);
        assert_eq!(status.monitor.state, MonitorState::RecalibrationRequired);
        guard.reset();
        let status = feed(&mut guard, 7.0, Vec3::zeros(), 0.0, Vec3::zeros());
        assert_eq!(status.monitor.state, MonitorState::Pending);
    }

    #[test]
    fn stale_or_repeated_frames_cannot_keep_or_establish_confirmation() {
        let mut guard = SpaceGuard::default();
        feed(&mut guard, 1.0, Vec3::zeros(), 0.0, Vec3::zeros());
        for i in 0..=20 {
            let status = guard.update(
                HostTime::from_secs_f64(1.01 + i as f64 * 0.01),
                [Vec3::zeros(); 3],
            );
            assert_eq!(status.monitor.state, MonitorState::Pending);
        }
        for i in 1..=30 {
            feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        let status = guard.update(HostTime::from_secs_f64(4.5), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.state, FloorState::Ready);
        assert_eq!(status.monitor.state, MonitorState::Pending);
        assert_eq!(status.monitor.reason, Some(MonitorReason::Stale));
    }

    #[test]
    fn correction_uses_positive_lag_and_rotated_device_local_offsets() {
        let mut guard = SpaceGuard::default();
        let offset = Vec3::new(0.03, -0.02, 0.07);
        let mut status = feed(&mut guard, 1.0, Vec3::zeros(), 0.12, offset);
        for i in 1..=20 {
            status = feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.12,
                offset,
            );
        }
        assert_eq!(status.monitor.state, MonitorState::Confirmed);
        assert!(status.monitor.residual_m.unwrap() < 1e-4);
    }

    #[test]
    fn both_ears_and_all_vr_devices_are_required() {
        let mut guard = SpaceGuard::default();
        let mut points = joints(1.0);
        points.retain(|(j, _)| *j != Joint::RightEar);
        for index in 0..2 {
            guard.observation(&observation(index, 1.0, &points), camera(index).1, 0.0);
        }
        let status = guard.update(HostTime::from_secs_f64(1.01), [Vec3::zeros(); 3]);
        assert_eq!(
            status.monitor.reason,
            Some(MonitorReason::LandmarksNotVisible)
        );
        let mut guard = SpaceGuard::default();
        for index in 0..2 {
            guard.observation(&observation(index, 1.0, &joints(1.0)), camera(index).1, 0.0);
        }
        let status = guard.update(HostTime::from_secs_f64(1.01), [Vec3::zeros(); 3]);
        assert_eq!(status.monitor.reason, Some(MonitorReason::NeedVr));
    }

    #[test]
    fn floor_percentile_rejects_a_single_low_outlier() {
        let mut guard = SpaceGuard::default();
        for i in 0..=30 {
            let time = 1.0 + i as f64 * 0.1;
            guard.feet.push_back(FootSample {
                time,
                feet: [
                    Vec3::new(-0.15, if i == 5 { -0.6 } else { -0.33 }, 0.0),
                    Vec3::new(0.15, -0.33, 0.0),
                ],
            });
        }
        let status = guard.estimate_floor();
        assert_eq!(status.state, FloorState::Ready);
        assert!((status.height_m.unwrap() + 0.33).abs() < 1e-10);
    }

    #[test]
    fn removed_cameras_cannot_validate_cached_data() {
        let mut guard = SpaceGuard::default();
        for i in 0..=30 {
            feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        guard.remove_camera(camera(1).0);
        let status = guard.update(HostTime::from_secs_f64(4.02), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.reason, Some(FloorReason::FeetNotVisible));
        assert_eq!(status.monitor.state, MonitorState::Pending);
    }

    #[test]
    fn asynchronous_cameras_interpolate_after_individual_lag_correction() {
        let mut guard = SpaceGuard::default();
        let mut status = guard.update(HostTime(0), [Vec3::zeros(); 3]);
        for i in 0..=80 {
            let time = 1.0 + i as f64 * 0.04;
            for (index, phase, lag) in [(0, 0.0, 0.1), (1, 0.02, -0.05)] {
                let corrected = time + phase;
                let mut frame = observation(index, corrected - lag, &joints(corrected));
                frame.received_at = HostTime::from_secs_f64(time + 0.03);
                guard.observation(&frame, camera(index).1, lag);
            }
            for vr_time in [time - 0.02, time + 0.02] {
                let points = joints(vr_time);
                for (device, point) in [
                    (VrDevice::Head, (points[0].1 + points[1].1) * 0.5),
                    (VrDevice::LeftWrist, points[2].1),
                    (VrDevice::RightWrist, points[3].1),
                ] {
                    guard.vr(&VrPoseSample {
                        device,
                        pose: Pose3 {
                            position: point,
                            rotation: Quat::identity(),
                        },
                        received_at: HostTime::from_secs_f64(vr_time),
                    });
                }
            }
            status = guard.update(HostTime::from_secs_f64(time + 0.03), [Vec3::zeros(); 3]);
        }
        assert_eq!(status.monitor.state, MonitorState::Confirmed);
        assert!(status.monitor.residual_m.unwrap() < 0.001);
        assert_eq!(status.floor.state, FloorState::Ready);
    }

    #[test]
    fn estimated_floor_latches_through_walking_and_occluded_feet() {
        let mut guard = SpaceGuard::default();
        let mut status = guard.update(HostTime(0), [Vec3::zeros(); 3]);
        for i in 0..=30 {
            status = feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        let established = status.floor.clone();
        assert_eq!(established.state, FloorState::Ready);
        for i in 0..=40 {
            let time = 4.1 + i as f64 * 0.1;
            let mut points = joints(time);
            for (joint, point) in &mut points {
                if matches!(joint, Joint::LeftHeel | Joint::LeftBigToe) {
                    point.y += 0.25 + 0.2 * time.sin();
                    point.z += 0.2 * time.cos();
                }
            }
            if i > 20 {
                points.retain(|(joint, _)| {
                    !matches!(
                        joint,
                        Joint::LeftHeel | Joint::LeftBigToe | Joint::RightHeel | Joint::RightBigToe
                    )
                });
            }
            for index in 0..2 {
                guard.observation(&observation(index, time, &points), camera(index).1, 0.0);
            }
            for (device, point) in [
                (VrDevice::Head, (points[0].1 + points[1].1) * 0.5),
                (VrDevice::LeftWrist, points[2].1),
                (VrDevice::RightWrist, points[3].1),
            ] {
                guard.vr(&VrPoseSample {
                    device,
                    pose: Pose3 {
                        position: point,
                        rotation: Quat::identity(),
                    },
                    received_at: HostTime::from_secs_f64(time),
                });
            }
            status = guard.update(HostTime::from_secs_f64(time + 0.01), [Vec3::zeros(); 3]);
            assert_eq!(status.floor, established);
            assert_eq!(status.monitor.state, MonitorState::Confirmed);
        }
        // Stale VR still closes the monitor gate without changing the calibrated
        // floor metric. Camera removal deliberately invalidates that metric.
        status = guard.update(HostTime::from_secs_f64(10.0), [Vec3::zeros(); 3]);
        assert_eq!(status.floor, established);
        assert_eq!(status.monitor.state, MonitorState::Pending);
        guard.remove_camera(camera(1).0);
        assert_eq!(
            guard
                .update(HostTime::from_secs_f64(10.0), [Vec3::zeros(); 3])
                .floor
                .state,
            FloorState::Pending
        );
    }

    #[test]
    fn explicit_floor_override_replaces_the_latched_estimate() {
        let mut guard = SpaceGuard::default();
        for i in 0..=30 {
            feed(
                &mut guard,
                1.0 + i as f64 * 0.1,
                Vec3::zeros(),
                0.0,
                Vec3::zeros(),
            );
        }
        assert!(guard.estimated_floor.is_some());
        guard.set_manual_floor(Some(-0.5)).unwrap();
        assert!(guard.estimated_floor.is_none());
        let status = guard.update(HostTime::from_secs_f64(4.01), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.height_m, Some(-0.5));
        assert_eq!(status.floor.source, Some(FloorSource::Manual));
        guard.set_manual_floor(None).unwrap();
        guard.set_board_floor(Some(-0.4)).unwrap();
        let status = guard.update(HostTime::from_secs_f64(4.02), [Vec3::zeros(); 3]);
        assert_eq!(status.floor.height_m, Some(-0.4));
        assert_eq!(status.floor.source, Some(FloorSource::Board));
    }
}
