use crate::{FusionConfig, JointPose, buffer::seconds, geometry::Measurement};
use mocap_core::{HostTime, Joint, TrackingMode, TrackingQuality, Vec3};

/// Velocity-assisted One-Euro filter with bounded output prediction.
/// Uses observation timestamps, never refreshes age by repeatedly reusing a frame.
#[derive(Default)]
pub(crate) struct JointFilter {
    position: Vec3,
    raw: Vec3,
    velocity: Vec3,
    last: Option<Measurement>,
}

fn alpha(cutoff: f64, dt: f64) -> f64 {
    let tau = 1.0 / (std::f64::consts::TAU * cutoff);
    dt / (dt + tau)
}
impl JointFilter {
    pub fn is_empty(&self) -> bool {
        self.last.is_none()
    }
    pub fn speed_at(&self, time: HostTime, config: &FusionConfig) -> f64 {
        // A stale derivative must not prevent fresh observations from recovering tracking.
        if self
            .last
            .is_none_or(|m| seconds(time, m.time) > config.lost_after_s)
        {
            0.0
        } else {
            self.speed()
        }
    }
    pub fn speed(&self) -> f64 {
        self.velocity.norm()
    }
    pub fn update(&mut self, m: Measurement, config: &FusionConfig) {
        if !m.position.iter().all(|x| x.is_finite()) || m.position.norm() > 1e5 {
            return;
        }
        if let Some(old) = self.last {
            let dt = seconds(m.time, old.time);
            if dt <= 0.0 {
                return;
            }
            if dt <= config.lost_after_s && old.mode == m.mode {
                let derivative = (m.position - self.raw) / dt;
                self.velocity +=
                    (derivative - self.velocity) * alpha(config.filter_min_cutoff_hz, dt);
                // Cap extreme derivative spikes before using them for prediction.
                if self.velocity.norm() > 12.0 {
                    self.velocity = self.velocity.normalize() * 12.0;
                }
                let cutoff = config.filter_min_cutoff_hz + config.filter_beta * self.speed();
                // Filter the innovation around constant-velocity motion, avoiding steady
                // movement lag. This propagation ends at an observed timestamp, not a
                // future output time; output extrapolation remains capped at 30 ms.
                self.position += self.velocity * dt;
                self.position += (m.position - self.position) * alpha(cutoff, dt);
            } else {
                self.position = m.position;
                self.velocity = Vec3::zeros();
            }
        } else {
            self.position = m.position;
        }
        self.raw = m.position;
        self.last = Some(m);
    }
    pub fn predict(&self, time: HostTime, config: &FusionConfig) -> Option<Vec3> {
        let m = self.last?;
        let age = seconds(time, m.time);
        if age > config.lost_after_s || age < -config.buffer.nearest_limit_s {
            return None;
        }
        Some(self.position + self.velocity * age.clamp(0.0, config.prediction_limit_s))
    }
    pub fn multiview_prior(&self, time: HostTime, config: &FusionConfig) -> Option<Vec3> {
        // Monocular depth is a completion hypothesis, not independent metric
        // evidence with which to reject a newly available calibrated view.
        (self.last?.mode == TrackingMode::MultiView)
            .then(|| self.predict(time, config))
            .flatten()
    }
    pub fn output(&self, joint: Joint, time: HostTime, config: &FusionConfig) -> JointPose {
        let position = self.predict(time, config);
        let age = self
            .last
            .map_or(f64::INFINITY, |m| seconds(time, m.time).max(0.0));
        let quality = if position.is_none() {
            TrackingQuality::Lost
        } else if age > config.degraded_after_s {
            TrackingQuality::Degraded
        } else {
            self.last.map_or(TrackingQuality::Lost, |m| m.quality)
        };
        JointPose {
            joint,
            position,
            quality,
            mode: if age > config.buffer.nearest_limit_s {
                TrackingMode::Predicted
            } else {
                self.last.map_or(TrackingMode::Predicted, |m| m.mode)
            },
            observation_time: self.last.map(|m| m.time),
            reprojection_error_px: self.last.map_or(0.0, |m| m.error_px),
            views: self.last.map_or(0, |m| m.views),
        }
    }

    pub fn observation(&self, joint: Joint, time: HostTime, config: &FusionConfig) -> JointPose {
        let mut evidence = self.output(joint, time, config);
        evidence.position = evidence.position.and(self.last.map(|m| m.position));
        evidence
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn measurement(time: f64, x: f64, mode: TrackingMode) -> Measurement {
        Measurement {
            position: Vec3::new(x, 0.0, 0.0),
            time: HostTime::from_secs_f64(time),
            quality: if mode == TrackingMode::Monocular {
                TrackingQuality::Degraded
            } else {
                TrackingQuality::Good
            },
            mode,
            error_px: 0.0,
            views: 2,
            rejected: 0,
            inliers: [true, true, false, false],
        }
    }
    #[test]
    fn constant_velocity_has_low_lag_and_stop_prediction_is_bounded() {
        let config = FusionConfig::default();
        let mut filter = JointFilter::default();
        for frame in 0..31 {
            let t = frame as f64 / 30.0;
            filter.update(measurement(t, 0.6 * t, TrackingMode::MultiView), &config);
        }
        assert!(
            (filter
                .predict(HostTime::from_secs_f64(1.0), &config)
                .expect("position")
                .x
                - 0.6)
                .abs()
                < 0.002
        );
        let a = filter.predict(HostTime::from_secs_f64(1.04), &config);
        let b = filter.predict(HostTime::from_secs_f64(1.12), &config);
        assert_eq!(a, b);
        for frame in 31..46 {
            let t = frame as f64 / 30.0;
            filter.update(measurement(t, 0.6, TrackingMode::MultiView), &config);
            assert!(
                (filter
                    .predict(HostTime::from_secs_f64(t + 0.03), &config)
                    .expect("stopped position")
                    .x
                    - 0.6)
                    .abs()
                    < 0.025
            );
        }
    }
    #[test]
    fn multiview_reinitializes_a_weak_monocular_prior() {
        let config = FusionConfig::default();
        let mut filter = JointFilter::default();
        filter.update(measurement(0.0, 3.0, TrackingMode::Monocular), &config);
        filter.update(measurement(0.03, 0.5, TrackingMode::MultiView), &config);
        assert_eq!(
            filter.predict(HostTime::from_secs_f64(0.04), &config),
            Some(Vec3::new(0.5, 0.0, 0.0))
        );
        assert_eq!(filter.speed(), 0.0);
    }
}
