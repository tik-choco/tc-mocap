use crate::{CalibrationError, Result, geometry, pnp};
use mocap_core::{CameraKey, CameraModel, Point3};
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};

/// Independent fused points and this camera's corresponding pixel detections.
/// The contributor list must be complete and must exclude the monitored camera.
#[derive(Debug, Clone)]
pub struct IndependentSkeleton {
    pub contributing_cameras: Vec<CameraKey>,
    pub world_points: Vec<Point3>,
    pub image_points: Vec<Vector2<f64>>,
}

/// Heuristic diagnosis, not proof of a physical camera movement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MonitorStatus {
    Stable,
    SporadicOutlier,
    GeometryChanged,
}

/// Aggregate monitor diagnostics, safe for ordinary logs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MonitorUpdate {
    pub status: MonitorStatus,
    pub median_error_px_720: f64,
    pub ewma_px_720: f64,
    pub cusum_px_720: f64,
    pub consecutive_elevated: usize,
}

/// Persistent increase detector in 720p-equivalent pixels.
#[derive(Debug, Clone, Copy)]
pub struct MonitorConfig {
    pub baseline_px_720: f64,
    pub ewma_alpha: f64,
    pub increase_px_720: f64,
    pub cusum_slack_px_720: f64,
    pub cusum_threshold_px_720: f64,
    pub max_increment_px_720: f64,
    pub persistent_frames: usize,
}

impl Default for MonitorConfig {
    fn default() -> Self {
        Self {
            baseline_px_720: 1.0,
            ewma_alpha: 0.2,
            increase_px_720: 2.0,
            cusum_slack_px_720: 0.75,
            cusum_threshold_px_720: 12.0,
            max_increment_px_720: 5.0,
            persistent_frames: 8,
        }
    }
}

impl MonitorConfig {
    /// Autofocus breathing can change intrinsics without moving the camera.
    /// Halve the error allowance and persistence; unknown focus is conservative
    /// here, but remains ineligible for a saved calibration profile.
    pub fn for_focus(focus: &crate::profile::FocusCondition) -> Self {
        match focus {
            crate::profile::FocusCondition::Auto | crate::profile::FocusCondition::Unknown => {
                Self {
                    ewma_alpha: 0.35,
                    increase_px_720: 1.0,
                    cusum_slack_px_720: 0.4,
                    cusum_threshold_px_720: 4.0,
                    persistent_frames: 4,
                    ..Self::default()
                }
            }
            _ => Self::default(),
        }
    }
}

/// EWMA/CUSUM monitor; timestamp errors and identity mistakes can resemble motion.
/// Call at a consistent cadence with time-aligned, independent observations.
pub struct RecalibrationMonitor {
    camera: CameraKey,
    config: MonitorConfig,
    ewma: f64,
    cusum: f64,
    elevated: usize,
    changed: bool,
}

impl RecalibrationMonitor {
    /// Start with a measured nominal reprojection baseline.
    pub fn new(camera: CameraKey, config: MonitorConfig) -> Result<Self> {
        if !config.baseline_px_720.is_finite()
            || config.baseline_px_720 < 0.0
            || !config.ewma_alpha.is_finite()
            || config.ewma_alpha <= 0.0
            || config.ewma_alpha > 1.0
            || ![
                config.increase_px_720,
                config.cusum_slack_px_720,
                config.cusum_threshold_px_720,
                config.max_increment_px_720,
            ]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
            || config.persistent_frames < 3
        {
            return Err(CalibrationError::InvalidInput("monitor configuration"));
        }
        Ok(Self {
            camera,
            config,
            ewma: config.baseline_px_720,
            cusum: 0.0,
            elevated: 0,
            changed: false,
        })
    }

    /// Compare this camera to a skeleton formed entirely from other cameras.
    pub fn observe(
        &mut self,
        model: &CameraModel,
        reference: &IndependentSkeleton,
    ) -> Result<MonitorUpdate> {
        if reference.contributing_cameras.is_empty()
            || reference.contributing_cameras.contains(&self.camera)
        {
            return Err(CalibrationError::ValidationOverlap);
        }
        if reference.world_points.len() < 3 {
            return Err(CalibrationError::InvalidInput("monitor correspondences"));
        }
        let errors = pnp::reprojection_residuals(
            &reference.world_points,
            &reference.image_points,
            &model.intrinsics,
            model.extrinsics,
        )?;
        let error =
            geometry::percentile(&errors, 0.5) * 720.0 / model.intrinsics.size.height as f64;
        self.update(error)
    }

    fn update(&mut self, error: f64) -> Result<MonitorUpdate> {
        if !error.is_finite() {
            return Err(CalibrationError::NumericalFailure);
        }
        let c = self.config;
        let increment = (error - c.baseline_px_720).min(c.max_increment_px_720);
        let clipped = c.baseline_px_720 + increment;
        self.ewma += c.ewma_alpha * (clipped - self.ewma);
        self.cusum = (self.cusum + increment - c.cusum_slack_px_720).max(0.0);
        let high = error > c.baseline_px_720 + c.increase_px_720;
        if high {
            self.elevated = self.elevated.saturating_add(1);
        } else {
            self.elevated = 0;
            // An isolated spike must not accumulate across widely separated events.
            self.cusum *= 0.5;
        }
        self.changed |= self.elevated >= c.persistent_frames
            && self.ewma > c.baseline_px_720 + c.increase_px_720
            && self.cusum >= c.cusum_threshold_px_720;
        Ok(MonitorUpdate {
            status: if self.changed {
                MonitorStatus::GeometryChanged
            } else if high {
                MonitorStatus::SporadicOutlier
            } else {
                MonitorStatus::Stable
            },
            median_error_px_720: error,
            ewma_px_720: self.ewma,
            cusum_px_720: self.cusum,
            consecutive_elevated: self.elevated,
        })
    }

    /// Clear the latched warning only after independently validated recalibration.
    pub fn reset_after_recalibration(&mut self) {
        self.ewma = self.config.baseline_px_720;
        self.cusum = 0.0;
        self.elevated = 0;
        self.changed = false;
    }
}

#[cfg(test)]
mod focus_tests {
    use super::*;
    use crate::profile::FocusCondition;
    use mocap_core::DeviceId;

    #[test]
    fn autofocus_detects_smaller_persistent_changes_without_latching_spikes() {
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let mut auto =
            RecalibrationMonitor::new(key, MonitorConfig::for_focus(&FocusCondition::Auto))
                .unwrap();
        let mut locked = RecalibrationMonitor::new(
            key,
            MonitorConfig::for_focus(&FocusCondition::Locked {
                setting_id: "fixed".into(),
            }),
        )
        .unwrap();
        assert_eq!(
            auto.update(8.0).unwrap().status,
            MonitorStatus::SporadicOutlier
        );
        for _ in 0..10 {
            assert_eq!(auto.update(1.0).unwrap().status, MonitorStatus::Stable);
        }
        for _ in 0..8 {
            auto.update(2.5).unwrap();
            locked.update(2.5).unwrap();
        }
        assert_eq!(
            auto.update(2.5).unwrap().status,
            MonitorStatus::GeometryChanged
        );
        assert_eq!(locked.update(2.5).unwrap().status, MonitorStatus::Stable);
        auto.reset_after_recalibration();
        assert_eq!(auto.update(1.0).unwrap().status, MonitorStatus::Stable);
    }
}
