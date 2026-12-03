//! Pinhole cameras in the shared internal frame.

use crate::{ConfigError, bounded, observe::ObservationConfig};
use mocap_core::{
    CameraKey, CameraModel, DeviceId, Distortion, Extrinsics, ImageSize, Intrinsics, Mat3, Quat,
    Vec3,
};
use serde::{Deserialize, Serialize};

/// Supported full-frame fixture resolutions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Resolution {
    Hd720,
    Hd1080,
}

impl Resolution {
    /// Return the calibrated full-frame image dimensions.
    pub fn size(self) -> ImageSize {
        match self {
            Self::Hd720 => ImageSize {
                width: 1280,
                height: 720,
            },
            Self::Hd1080 => ImageSize {
                width: 1920,
                height: 1080,
            },
        }
    }
}

/// A true camera model and independently configurable observation stream.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VirtualCamera {
    pub key: CameraKey,
    pub model: CameraModel,
    pub stream: ObservationConfig,
}

/// Build an arbitrary camera pose looking towards a target, with +v down.
pub fn looking_at(
    position: Vec3,
    target: Vec3,
    resolution: Resolution,
    distortion: Distortion,
) -> Result<CameraModel, ConfigError> {
    if !position
        .iter()
        .chain(target.iter())
        .all(|v| bounded(*v, -10000.0, 10000.0))
    {
        return Err(ConfigError("camera pose must be finite and bounded"));
    }
    let direction = target - position;
    if direction.norm() < 1e-6 || direction.cross(&Vec3::y()).norm() < 1e-6 {
        return Err(ConfigError("camera view must have a nonvertical direction"));
    }
    let forward = direction.normalize();
    let right = forward.cross(&Vec3::y()).normalize();
    let down = forward.cross(&right);
    let rotation = Quat::from_matrix(&Mat3::from_rows(&[
        right.transpose(),
        down.transpose(),
        forward.transpose(),
    ]));
    let size = resolution.size();
    let model = CameraModel {
        intrinsics: Intrinsics {
            size,
            fx: size.width as f64 * 0.75,
            fy: size.width as f64 * 0.75,
            cx: size.width as f64 * 0.5,
            cy: size.height as f64 * 0.5,
            distortion,
            revision: 1,
        },
        extrinsics: Extrinsics {
            rotation,
            translation: -(rotation * position),
        },
    };
    validate_model(&model)?;
    Ok(model)
}

/// Build one to 32 equally spaced cameras, starting in front of the subject.
pub fn ring(
    count: usize,
    radius_m: f64,
    camera_height_m: f64,
    subject_height_m: f64,
    resolution: Resolution,
) -> Result<Vec<VirtualCamera>, ConfigError> {
    if !(1..=32).contains(&count)
        || !bounded(radius_m, 0.5, 1000.0)
        || !bounded(camera_height_m, 0.0, 100.0)
        || !bounded(subject_height_m, 0.6, 2.5)
    {
        return Err(ConfigError("invalid camera ring parameters"));
    }
    (0..count)
        .map(|index| {
            let angle = std::f64::consts::TAU * index as f64 / count as f64;
            Ok(VirtualCamera {
                key: CameraKey {
                    device: DeviceId(index as u64 + 1),
                    index: 0,
                },
                model: looking_at(
                    Vec3::new(
                        radius_m * angle.sin(),
                        camera_height_m,
                        -radius_m * angle.cos(),
                    ),
                    Vec3::new(0.0, subject_height_m * 0.5, 0.0),
                    resolution,
                    Distortion::default(),
                )?,
                stream: ObservationConfig::default(),
            })
        })
        .collect()
}

pub(crate) fn validate_model(model: &CameraModel) -> Result<(), ConfigError> {
    let k = model.intrinsics;
    let d = k.distortion;
    if k.size.width == 0
        || k.size.height == 0
        || k.size.width > 8192
        || k.size.height > 8192
        || !bounded(k.fx, 1.0, 100000.0)
        || !bounded(k.fy, 1.0, 100000.0)
        || !bounded(k.cx, 0.0, k.size.width as f64)
        || !bounded(k.cy, 0.0, k.size.height as f64)
        || ![d.k1, d.k2, d.p1, d.p2, d.k3]
            .into_iter()
            .all(|v| bounded(v, -1.0, 1.0))
        || !model
            .extrinsics
            .translation
            .iter()
            .all(|v| bounded(*v, -10000.0, 10000.0))
        || !model
            .extrinsics
            .rotation
            .coords
            .iter()
            .all(|v| v.is_finite())
        || (model.extrinsics.rotation.norm() - 1.0).abs() > 1e-8
    {
        return Err(ConfigError("invalid camera model"));
    }
    Ok(())
}
