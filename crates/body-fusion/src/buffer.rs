use mocap_core::{CameraEpoch, CameraKey, HostTime, JOINT_COUNT, Joint, Pose2DObservation};
use nalgebra::Vector2;
use std::collections::VecDeque;

/// Bounded per-camera interpolation and timing policy, in seconds and metres.
#[derive(Debug, Clone)]
pub struct BufferConfig {
    pub history_s: f64,
    pub max_frames: usize,
    pub interpolation_gap_s: f64,
    pub nearest_limit_s: f64,
    pub max_time_error_m: f64,
    pub uncertainty_scale_s: f64,
}
impl Default for BufferConfig {
    fn default() -> Self {
        Self {
            history_s: 0.3,
            max_frames: 64,
            interpolation_gap_s: 0.05,
            nearest_limit_s: 0.08,
            max_time_error_m: 0.08,
            uncertainty_scale_s: 0.02,
        }
    }
}

/// Per-joint pixel offsets to subtract and raw-score multipliers for one model.
/// Corrections apply to the full distorted calibration image; default is identity.
#[derive(Debug, Clone, Copy)]
pub struct ModelBias {
    pub pixel_offsets: [Vector2<f64>; JOINT_COUNT],
    pub score_multipliers: [f64; JOINT_COUNT],
}
impl Default for ModelBias {
    fn default() -> Self {
        Self {
            pixel_offsets: [Vector2::zeros(); JOINT_COUNT],
            score_multipliers: [1.0; JOINT_COUNT],
        }
    }
}
impl ModelBias {
    pub(crate) fn sanitized(mut self) -> Self {
        for i in 0..JOINT_COUNT {
            if !self.pixel_offsets[i].iter().all(|v| v.is_finite()) {
                self.pixel_offsets[i] = Vector2::zeros();
            }
            if !self.score_multipliers[i].is_finite() || self.score_multipliers[i] < 0.0 {
                self.score_multipliers[i] = 1.0;
            }
        }
        self
    }
}

/// Interpolated or nearest-frame detection including residual time uncertainty.
#[derive(Debug, Clone, Copy)]
pub struct JointEstimate2D {
    pub pixel: Vector2<f64>,
    pub score: f64,
    pub observation_time: HostTime,
    pub time_uncertainty_s: f64,
    pub interpolated: bool,
}

#[derive(Clone, Copy)]
pub(crate) struct Detection {
    pub pixel: Vector2<f64>,
    pub score: f64,
}
#[derive(Clone)]
pub(crate) struct BufferedFrame {
    camera: CameraKey,
    epoch: CameraEpoch,
    sequence: u64,
    pub time: HostTime,
    uncertainty_s: f64,
    pub joints: [Option<Detection>; JOINT_COUNT],
}
impl BufferedFrame {
    pub fn from_observation(obs: &Pose2DObservation, bias: &ModelBias) -> Self {
        let mut frame = Self {
            camera: obs.camera,
            epoch: obs.epoch,
            sequence: obs.sequence,
            time: obs.frame_time,
            uncertainty_s: obs.frame_time_uncertainty_ns as f64 * 1e-9,
            joints: [None; JOINT_COUNT],
        };
        for o in &obs.joints {
            if !o.u.is_finite()
                || !o.v.is_finite()
                || !o.score.is_finite()
                || o.score <= 0.0
                || o.visibility.is_some_and(|v| !v.is_finite() || v <= 0.0)
            {
                continue;
            }
            let i = o.joint.index();
            let detection = Detection {
                pixel: Vector2::new(f64::from(o.u), f64::from(o.v)) - bias.pixel_offsets[i],
                score: (f64::from(o.score) * bias.score_multipliers[i]).clamp(0.0, 1.0)
                    * f64::from(o.visibility.unwrap_or(1.0).clamp(0.0, 1.0)),
            };
            if frame.joints[i].is_none_or(|old| old.score < detection.score) {
                frame.joints[i] = Some(detection);
            }
        }
        frame
    }
}

/// One camera's short history. Storage is reserved once and bounded by capacity.
pub struct ObservationBuffer {
    config: BufferConfig,
    frames: VecDeque<BufferedFrame>,
    identity: Option<(CameraKey, CameraEpoch)>,
}
impl ObservationBuffer {
    /// Reserve up to 512 frames; invalid numeric settings use defaults.
    pub fn new(mut config: BufferConfig) -> Self {
        let defaults = BufferConfig::default();
        config.max_frames = config.max_frames.clamp(2, 512);
        macro_rules! positive { ($($field:ident),*) => {$(
            if !config.$field.is_finite() || config.$field <= 0.0 { config.$field = defaults.$field; }
        )*}; }
        positive!(
            history_s,
            interpolation_gap_s,
            nearest_limit_s,
            max_time_error_m,
            uncertainty_scale_s
        );
        Self {
            frames: VecDeque::with_capacity(config.max_frames),
            config,
            identity: None,
        }
    }
    /// Reject wrong-camera, duplicate and old-epoch frames; newer epochs reset history.
    pub fn push(&mut self, observation: Pose2DObservation) -> bool {
        if observation.frame_time_uncertainty_ns < 0 {
            return false;
        }
        self.push_frame(BufferedFrame::from_observation(
            &observation,
            &ModelBias::default(),
        ))
    }
    pub(crate) fn push_frame(&mut self, frame: BufferedFrame) -> bool {
        if let Some((camera, epoch)) = self.identity {
            if frame.camera != camera || frame.epoch < epoch {
                return false;
            }
            if frame.epoch > epoch {
                self.frames.clear();
            }
        }
        if self
            .frames
            .iter()
            .any(|f| f.sequence == frame.sequence || f.time == frame.time)
        {
            return false;
        }
        if self
            .frames
            .back()
            .is_some_and(|last| seconds(last.time, frame.time) > self.config.history_s)
        {
            return false;
        }
        self.identity = Some((frame.camera, frame.epoch));
        if self.frames.len() == self.config.max_frames {
            self.frames.pop_front();
        }
        let index = self
            .frames
            .iter()
            .position(|f| f.time > frame.time)
            .unwrap_or(self.frames.len());
        self.frames.insert(index, frame);
        if let Some(last) = self.frames.back() {
            let latest = last.time;
            while self
                .frames
                .front()
                .is_some_and(|first| seconds(latest, first.time) > self.config.history_s)
            {
                self.frames.pop_front();
            }
        }
        true
    }
    /// Number of retained frames.
    pub fn len(&self) -> usize {
        self.frames.len()
    }
    /// Whether the history is empty.
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }
    /// Estimate at `time`, penalising speed times residual time uncertainty.
    pub fn estimate(
        &self,
        time: HostTime,
        joint: Joint,
        speed_m_s: f64,
    ) -> Option<JointEstimate2D> {
        let (mut before, mut after) = (None, None);
        for frame in &self.frames {
            let Some(detection) = frame.joints[joint.index()] else {
                continue;
            };
            if frame.time <= time {
                before = Some((frame, detection));
            }
            if frame.time >= time {
                after = Some((frame, detection));
                break;
            }
        }
        let mut estimate = if let (Some((a, da)), Some((b, db))) = (before, after)
            && a.time != b.time
            && seconds(b.time, a.time) <= self.config.interpolation_gap_s
        {
            let fraction = seconds(time, a.time) / seconds(b.time, a.time);
            JointEstimate2D {
                pixel: da.pixel + (db.pixel - da.pixel) * fraction,
                score: da.score.min(db.score),
                observation_time: time,
                // Allow for interpolation curvature, independently of clock uncertainty.
                time_uncertainty_s: a.uncertainty_s.max(b.uncertainty_s)
                    + seconds(b.time, a.time) * 0.1,
                interpolated: true,
            }
        } else {
            let nearest = match (before, after) {
                (Some(a), Some(b)) => {
                    if seconds(time, a.0.time).abs() <= seconds(b.0.time, time).abs() {
                        a
                    } else {
                        b
                    }
                }
                (Some(a), None) | (None, Some(a)) => a,
                (None, None) => return None,
            };
            let age = seconds(time, nearest.0.time).abs();
            if age > self.config.nearest_limit_s {
                return None;
            }
            JointEstimate2D {
                pixel: nearest.1.pixel,
                score: nearest.1.score,
                observation_time: nearest.0.time,
                time_uncertainty_s: nearest.0.uncertainty_s + age,
                interpolated: false,
            }
        };
        if !speed_m_s.is_finite() {
            return None;
        }
        let displacement = speed_m_s.abs() * estimate.time_uncertainty_s;
        if displacement > self.config.max_time_error_m {
            return None;
        }
        let timing = estimate.time_uncertainty_s / self.config.uncertainty_scale_s;
        let motion = displacement / (self.config.max_time_error_m * 0.5);
        estimate.score /= 1.0 + timing * timing + motion * motion;
        Some(estimate)
    }
}
pub(crate) fn seconds(later: HostTime, earlier: HostTime) -> f64 {
    later.0.saturating_sub(earlier.0) as f64 * 1e-9
}
