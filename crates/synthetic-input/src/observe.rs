//! Seeded detections, exposure timestamps, clocks and delivery latency.

use crate::{ConfigError, bounded, motion::GroundTruth, noise, rig::VirtualCamera};
use mocap_core::{
    CameraEpoch, CameraModel, ClockId, ClockMapping, DetailObservation2D, DetailPoint, HostTime,
    JOINT_COUNT, Joint, Observation2D, Point3, Pose2DObservation, SessionId, TimestampKind,
};
use rand::{SeedableRng, rngs::StdRng};
use serde::{Deserialize, Serialize};

/// Device clock: `device = (host - offset) * (1 + drift_ppm / 1e6)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct ClockConfig {
    pub offset_s: f64,
    pub drift_ppm: f64,
}

impl ClockConfig {
    /// Exact affine ground truth, including a device-clock reset origin.
    pub fn mapping(
        self,
        clock: ClockId,
        updated_at: HostTime,
        reset_at: Option<HostTime>,
    ) -> ClockMapping {
        ClockMapping {
            clock,
            a: 1.0 / (1.0 + self.drift_ppm * 1e-6),
            b_ns: reset_at.map_or(self.offset_s * 1e9, |time| time.0 as f64),
            uncertainty_ns: 1.0,
            updated_at,
        }
    }
}

/// Independent sampling and error settings for one camera.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObservationConfig {
    /// Detailed face/hands use an independent RNG and the same pixel noise scale.
    pub details_enabled: bool,
    /// Independent detail noise overrides; None inherits body pixel noise.
    pub face_pixel_noise_std: Option<f64>,
    pub hand_pixel_noise_std: Option<f64>,
    /// Independent per-detail-point missing-detection probability.
    pub detail_dropout: f64,
    /// Omit details behind another detail by >15 mm within this pixel radius.
    pub detail_occlusion_radius_px: f64,
    pub fps: f64,
    pub pixel_noise_std: f64,
    /// Drop probability indexed by `Joint::index()`.
    pub dropout: [f64; JOINT_COUNT],
    /// Farther joints within this pixel radius are omitted. Zero disables it.
    pub occlusion_radius_px: f64,
    pub score_min: f32,
    pub score_max: f32,
    pub model_id: String,
    /// Physical exposure offset relative to the nominal frame cadence.
    pub frame_offset_s: f64,
    /// Uniform exposure jitter in +/- seconds; must be below half a period.
    pub frame_jitter_s: f64,
    pub clock: ClockConfig,
    pub delivery_latency_s: f64,
    /// Uniform delivery jitter in +/- seconds, bounded by latency.
    pub delivery_jitter_s: f64,
}

impl Default for ObservationConfig {
    fn default() -> Self {
        Self {
            details_enabled: true,
            face_pixel_noise_std: None,
            hand_pixel_noise_std: None,
            detail_dropout: 0.0,
            detail_occlusion_radius_px: 0.0,
            fps: 30.0,
            pixel_noise_std: 0.0,
            dropout: [0.0; JOINT_COUNT],
            occlusion_radius_px: 0.0,
            score_min: 0.9,
            score_max: 1.0,
            model_id: "synthetic-body-v1".into(),
            frame_offset_s: 0.0,
            frame_jitter_s: 0.0,
            clock: ClockConfig::default(),
            delivery_latency_s: 0.02,
            delivery_jitter_s: 0.0,
        }
    }
}

impl ObservationConfig {
    /// Validate finite, bounded rates, probabilities and clock values.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !bounded(self.fps, 0.1, 1000.0)
            || self
                .face_pixel_noise_std
                .is_some_and(|v| !bounded(v, 0.0, 1000.0))
            || self
                .hand_pixel_noise_std
                .is_some_and(|v| !bounded(v, 0.0, 1000.0))
            || !bounded(self.detail_dropout, 0.0, 1.0)
            || !bounded(self.detail_occlusion_radius_px, 0.0, 1000.0)
            || !bounded(self.pixel_noise_std, 0.0, 1000.0)
            || !self.dropout.iter().all(|v| bounded(*v, 0.0, 1.0))
            || !bounded(self.occlusion_radius_px, 0.0, 1000.0)
            || !bounded(self.score_min as f64, 0.0, 1.0)
            || !bounded(self.score_max as f64, self.score_min as f64, 1.0)
            || self.model_id.is_empty()
            || self.model_id.len() > 128
            || !bounded(self.frame_offset_s, 0.0, 10.0)
            || !bounded(self.frame_jitter_s, 0.0, 0.49 / self.fps)
            || !bounded(self.clock.offset_s, -86400.0, 86400.0)
            || !bounded(self.clock.drift_ppm, -100000.0, 100000.0)
            || !bounded(self.delivery_latency_s, 1e-6, 10.0)
            || !bounded(self.delivery_jitter_s, 0.0, self.delivery_latency_s - 1e-6)
        {
            return Err(ConfigError("invalid observation stream parameters"));
        }
        Ok(())
    }
}

/// A valid observation plus the true exposure, remote timestamp and advertised calibration.
#[derive(Debug, Clone, PartialEq)]
pub struct ObservationPacket {
    pub observation: Pose2DObservation,
    pub exposure_time: HostTime,
    pub source_timestamp_ns: i64,
    pub clock_mapping: ClockMapping,
    pub session: SessionId,
    /// May intentionally disagree with the true projection model under a fault.
    pub calibration: CameraModel,
}

/// Mutable seeded stream generator; random state is private to one camera.
pub struct Observer {
    pub(crate) rng: StdRng,
    detail_rng: StdRng,
}

impl Observer {
    /// A given seed and call order produce identical observations.
    pub fn new(seed: u64) -> Self {
        Self {
            rng: StdRng::seed_from_u64(seed),
            detail_rng: StdRng::seed_from_u64(seed ^ 0x92d78269a4b73c15),
        }
    }

    /// Draw exposure time relative to a nominal cadence.
    pub fn exposure_time(&mut self, config: &ObservationConfig, nominal_s: f64) -> HostTime {
        HostTime::from_secs_f64(
            (nominal_s + config.frame_offset_s + uniform(&mut self.rng, config.frame_jitter_s))
                .max(0.0),
        )
    }

    /// Project one ground truth pose with the camera's true geometry.
    pub fn observe(
        &mut self,
        camera: &VirtualCamera,
        truth: &GroundTruth,
        sequence: u64,
    ) -> ObservationPacket {
        let config = &camera.stream;
        let mut candidates = Vec::with_capacity(JOINT_COUNT);
        let size = camera.model.intrinsics.size;
        for joint in Joint::ALL {
            let world = Point3::from(truth.joints[joint.index()]);
            if let Some(pixel) = camera.model.project(&world)
                && inside(pixel.x, pixel.y, size.width, size.height)
            {
                candidates.push((
                    joint,
                    pixel,
                    camera.model.extrinsics.world_to_camera(&world).z,
                ));
            }
        }
        let mut joints = Vec::with_capacity(candidates.len());
        use rand::Rng;
        for (joint, pixel, depth) in &candidates {
            if self.rng.random::<f64>() < config.dropout[joint.index()] {
                continue;
            }
            let occluded = config.occlusion_radius_px > 0.0
                && candidates.iter().any(|(other, near, z)| {
                    other != joint
                        && depth - z > 0.03
                        && (near - pixel).norm() < config.occlusion_radius_px
                });
            if occluded {
                continue;
            }
            let u = (pixel.x + noise(&mut self.rng, config.pixel_noise_std)) as f32;
            let v = (pixel.y + noise(&mut self.rng, config.pixel_noise_std)) as f32;
            if !inside(u as f64, v as f64, size.width, size.height) {
                continue;
            }
            let score =
                config.score_min + (config.score_max - config.score_min) * self.rng.random::<f32>();
            joints.push(Observation2D {
                joint: *joint,
                u,
                v,
                score,
                visibility: Some(1.0),
            });
        }
        let mapping = config
            .clock
            .mapping(ClockId(camera.key.device.0), truth.time, None);
        let latency = config.delivery_latency_s + uniform(&mut self.rng, config.delivery_jitter_s);
        let mut details = Vec::new();
        if config.details_enabled
            && let Some(truth) = &truth.details
        {
            let candidates: Vec<_> = truth
                .points
                .iter()
                .enumerate()
                .filter_map(|(i, world)| {
                    let world = Point3::from(*world);
                    camera
                        .model
                        .project(&world)
                        .map(|pixel| (i, pixel, camera.model.extrinsics.world_to_camera(&world).z))
                })
                .collect();
            for (i, pixel, depth) in &candidates {
                if self.detail_rng.random::<f64>() < config.detail_dropout {
                    continue;
                }
                if config.detail_occlusion_radius_px > 0.0
                    && candidates.iter().any(|(other, near, z)| {
                        other != i
                            && depth - z > 0.015
                            && (near - pixel).norm() < config.detail_occlusion_radius_px
                    })
                {
                    continue;
                }
                let point = DetailPoint::from_index(*i).unwrap();
                let sigma = if point.is_face() {
                    config.face_pixel_noise_std
                } else {
                    config.hand_pixel_noise_std
                }
                .unwrap_or(config.pixel_noise_std);
                let u = (pixel.x + noise(&mut self.detail_rng, sigma)) as f32;
                let v = (pixel.y + noise(&mut self.detail_rng, sigma)) as f32;
                if inside(u as f64, v as f64, size.width, size.height) {
                    details.push(DetailObservation2D {
                        point,
                        u,
                        v,
                        score: config.score_min
                            + (config.score_max - config.score_min)
                                * self.detail_rng.random::<f32>(),
                    });
                }
            }
        }
        ObservationPacket {
            observation: Pose2DObservation {
                details,
                camera: camera.key,
                epoch: CameraEpoch(1),
                sequence,
                model_id: config.model_id.clone(),
                intrinsics_revision: camera.model.intrinsics.revision,
                image_size: size,
                frame_time: truth.time,
                frame_time_uncertainty_ns: 1,
                timestamp_kind: TimestampKind::Sensor,
                received_at: truth.time.add_secs(latency),
                joints,
            },
            exposure_time: truth.time,
            source_timestamp_ns: mapping.to_device(truth.time),
            clock_mapping: mapping,
            session: SessionId(1),
            calibration: camera.model,
        }
    }
}

fn inside(x: f64, y: f64, width: u32, height: u32) -> bool {
    x.is_finite() && y.is_finite() && x >= 0.0 && x < width as f64 && y >= 0.0 && y < height as f64
}

pub(crate) fn uniform(rng: &mut impl rand::Rng, radius: f64) -> f64 {
    (rng.random::<f64>() * 2.0 - 1.0) * radius
}
