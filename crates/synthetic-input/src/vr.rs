//! Synthetic device poses with independent latency and noise.

use crate::{ConfigError, bounded, motion::GroundTruth, noise, observe::uniform};
use mocap_core::{HostTime, Joint, Pose3, Quat, Vec3, VrDevice, VrPoseSample, VrPoseSource};
use rand::{SeedableRng, rngs::StdRng};
use serde::{Deserialize, Serialize};

/// HMD offset is expressed in the head's local frame, relative to the nose joint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VrConfig {
    pub fps: f64,
    pub head_offset_m: Vec3,
    pub position_noise_std_m: f64,
    pub rotation_noise_std_rad: f64,
    pub latency_s: f64,
    pub latency_jitter_s: f64,
}

impl Default for VrConfig {
    fn default() -> Self {
        Self {
            fps: 90.0,
            head_offset_m: Vec3::new(0.0, 0.02, 0.04),
            position_noise_std_m: 0.0,
            rotation_noise_std_rad: 0.0,
            latency_s: 0.01,
            latency_jitter_s: 0.0,
        }
    }
}

impl VrConfig {
    /// Validate replay rates and finite noise bounds.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !bounded(self.fps, 0.1, 1000.0)
            || !self.head_offset_m.iter().all(|v| bounded(*v, -1.0, 1.0))
            || !bounded(self.position_noise_std_m, 0.0, 1.0)
            || !bounded(self.rotation_noise_std_rad, 0.0, 1.0)
            || !bounded(self.latency_s, 1e-6, 10.0)
            || !bounded(self.latency_jitter_s, 0.0, self.latency_s - 1e-6)
        {
            return Err(ConfigError("invalid VR stream parameters"));
        }
        Ok(())
    }
}

/// A device sample and its capture-time and noiseless pose references.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrPacket {
    pub sample: VrPoseSample,
    pub capture_time: HostTime,
    pub truth: Pose3,
}

/// Seeded synthetic HMD and controller-derived wrist source.
pub struct VrGenerator {
    rng: StdRng,
}

impl VrGenerator {
    /// Make a reproducible stream independent of camera random state.
    pub fn new(seed: u64) -> Self {
        Self {
            rng: StdRng::seed_from_u64(seed),
        }
    }

    /// Produce the three devices at the same physical capture time.
    pub fn sample(&mut self, config: &VrConfig, truth: &GroundTruth) -> [VrPacket; 3] {
        let rotation = truth.trackers[0].pose.rotation;
        [
            (VrDevice::Head, Joint::Nose),
            (VrDevice::LeftWrist, Joint::LeftWrist),
            (VrDevice::RightWrist, Joint::RightWrist),
        ]
        .map(|(device, joint)| {
            let offset = if device == VrDevice::Head {
                rotation * config.head_offset_m
            } else {
                Vec3::zeros()
            };
            let pose = Pose3 {
                position: truth.joints[joint.index()] + offset,
                rotation,
            };
            let position_noise =
                Vec3::from_fn(|_, _| noise(&mut self.rng, config.position_noise_std_m));
            let rotation_noise =
                Vec3::from_fn(|_, _| noise(&mut self.rng, config.rotation_noise_std_rad));
            let latency = config.latency_s + uniform(&mut self.rng, config.latency_jitter_s);
            VrPacket {
                sample: VrPoseSample {
                    device,
                    pose: Pose3 {
                        position: pose.position + position_noise,
                        rotation: rotation * Quat::from_scaled_axis(rotation_noise),
                    },
                    received_at: truth.time.add_secs(latency),
                },
                capture_time: truth.time,
                truth: pose,
            }
        })
    }
}

/// Replay adapter retaining only samples already delivered to the caller.
#[derive(Default)]
pub struct VrReplaySource {
    latest: [Option<VrPoseSample>; 3],
}

impl VrReplaySource {
    /// Accept a delivered sample; late arrivals never replace a newer receive time.
    pub fn receive(&mut self, sample: VrPoseSample) {
        let slot = &mut self.latest[device_index(sample.device)];
        if slot.is_none_or(|old| old.received_at <= sample.received_at) {
            *slot = Some(sample);
        }
    }
}

impl VrPoseSource for VrReplaySource {
    fn latest(&self, device: VrDevice) -> Option<VrPoseSample> {
        self.latest[device_index(device)]
    }
}

fn device_index(device: VrDevice) -> usize {
    match device {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}
