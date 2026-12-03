//! Single-person ROI state and redetection scheduling.

use crate::{
    InferenceError, Roi,
    preprocess::{error, validate_roi},
};
use mocap_core::{ImageSize, Observation2D};

/// Tracking thresholds and smoothing in source pixels.
#[derive(Debug, Clone, Copy)]
pub struct RoiConfig {
    pub redetect_interval: u32,
    pub min_joints: usize,
    pub min_score: f32,
    pub margin: f32,
    /// Weight of the new ROI, in `(0,1]`.
    pub smoothing: f32,
}
impl Default for RoiConfig {
    fn default() -> Self {
        Self {
            redetect_interval: 30,
            min_joints: 6,
            min_score: 0.3,
            margin: 1.25,
            smoothing: 0.5,
        }
    }
}

/// One tracker per camera; loss never supplies zero-filled joints.
pub struct RoiTracker {
    config: RoiConfig,
    roi: Option<Roi>,
    since_detection: u32,
    size: Option<ImageSize>,
}
impl RoiTracker {
    /// Create a tracker with validated thresholds.
    pub fn new(config: RoiConfig) -> Result<Self, InferenceError> {
        if config.redetect_interval == 0
            || config.min_joints < 2
            || !config.min_score.is_finite()
            || !config.margin.is_finite()
            || config.margin < 1.0
            || !config.smoothing.is_finite()
            || config.smoothing <= 0.0
            || config.smoothing > 1.0
        {
            return Err(error("invalid ROI tracker config"));
        }
        Ok(Self {
            config,
            roi: None,
            since_detection: 0,
            size: None,
        })
    }
    /// Current tracked region, if valid.
    pub fn current(&self) -> Option<Roi> {
        self.roi
    }
    /// True at startup, on loss/size change, and at the periodic deadline.
    pub fn needs_detection(&self, size: ImageSize) -> bool {
        self.size != Some(size)
            || self.roi.is_none()
            || self.since_detection >= self.config.redetect_interval
    }
    /// Seed from a caller-selected detector rectangle.
    pub fn detected(&mut self, roi: Roi, size: ImageSize) -> Result<(), InferenceError> {
        validate_roi(roi)?;
        if size.width == 0 || size.height == 0 || !overlaps(roi, size) {
            return Err(error("ROI outside frame"));
        }
        self.roi = Some(roi);
        self.size = Some(size);
        self.since_detection = 0;
        Ok(())
    }
    /// Drop the tracked region after detector failure.
    pub fn lost(&mut self) {
        self.roi = None;
    }
    /// Derive a smoothed bbox from confident in-frame keypoints.
    pub fn update(&mut self, joints: &[Observation2D], size: ImageSize) {
        self.since_detection = self.since_detection.saturating_add(1);
        if self.size != Some(size) {
            self.roi = None;
        }
        self.size = Some(size);
        let valid: Vec<_> = joints
            .iter()
            .filter(|j| {
                j.score.is_finite()
                    && j.score >= self.config.min_score
                    && j.u.is_finite()
                    && j.v.is_finite()
                    && j.u >= 0.0
                    && j.v >= 0.0
                    && j.u < size.width as f32
                    && j.v < size.height as f32
            })
            .collect();
        if valid.len() < self.config.min_joints {
            self.lost();
            return;
        }
        let min_u = valid.iter().map(|j| j.u).fold(f32::INFINITY, f32::min);
        let min_v = valid.iter().map(|j| j.v).fold(f32::INFINITY, f32::min);
        let max_u = valid.iter().map(|j| j.u).fold(f32::NEG_INFINITY, f32::max);
        let max_v = valid.iter().map(|j| j.v).fold(f32::NEG_INFINITY, f32::max);
        if max_u - min_u < 1.0 || max_v - min_v < 1.0 {
            self.lost();
            return;
        }
        let w = (max_u - min_u) * self.config.margin;
        let h = (max_v - min_v) * self.config.margin;
        let mut next = Roi {
            x: (min_u + max_u - w) / 2.0,
            y: (min_v + max_v - h) / 2.0,
            width: w,
            height: h,
        };
        if let Some(previous) = self.roi {
            let s = self.config.smoothing;
            next = Roi {
                x: previous.x * (1.0 - s) + next.x * s,
                y: previous.y * (1.0 - s) + next.y * s,
                width: previous.width * (1.0 - s) + next.width * s,
                height: previous.height * (1.0 - s) + next.height * s,
            };
        }
        self.roi = (validate_roi(next).is_ok() && overlaps(next, size)).then_some(next);
    }
}
fn overlaps(roi: Roi, size: ImageSize) -> bool {
    roi.x + roi.width > 0.0
        && roi.y + roi.height > 0.0
        && roi.x < size.width as f32
        && roi.y < size.height as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::Joint;
    #[test]
    fn startup_periodic_loss_smoothing_and_resize() {
        let size = ImageSize {
            width: 100,
            height: 100,
        };
        let mut tracker = RoiTracker::new(RoiConfig {
            redetect_interval: 2,
            min_joints: 2,
            margin: 1.0,
            ..Default::default()
        })
        .expect("config");
        assert!(tracker.needs_detection(size));
        tracker
            .detected(
                Roi {
                    x: 10.0,
                    y: 10.0,
                    width: 20.0,
                    height: 20.0,
                },
                size,
            )
            .expect("seed");
        let joints = [
            Observation2D {
                joint: Joint::LeftHip,
                u: 20.0,
                v: 20.0,
                score: 0.8,
                visibility: None,
            },
            Observation2D {
                joint: Joint::RightAnkle,
                u: 40.0,
                v: 40.0,
                score: 0.8,
                visibility: None,
            },
        ];
        tracker.update(&joints, size);
        assert!(!tracker.needs_detection(size));
        assert_eq!(tracker.current().expect("roi").x, 15.0);
        tracker.update(&joints, size);
        assert!(tracker.needs_detection(size));
        tracker
            .detected(tracker.current().expect("roi"), size)
            .expect("seed");
        assert!(!tracker.needs_detection(size));
        tracker.update(&[], size);
        assert!(tracker.current().is_none());
        assert!(tracker.needs_detection(size));
        tracker
            .detected(
                Roi {
                    x: 10.0,
                    y: 10.0,
                    width: 20.0,
                    height: 20.0,
                },
                size,
            )
            .expect("seed");
        assert!(tracker.needs_detection(ImageSize {
            width: 200,
            height: 100
        }));
        let low = joints.map(|mut j| {
            j.score = 0.1;
            j
        });
        tracker.update(&low, size);
        assert!(tracker.current().is_none());
        assert!(
            tracker
                .detected(
                    Roi {
                        x: 200.0,
                        y: 10.0,
                        width: 20.0,
                        height: 20.0
                    },
                    size
                )
                .is_err()
        );
    }
}
