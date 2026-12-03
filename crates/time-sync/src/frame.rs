use crate::estimator::MAX_DRIFT;
use crate::media::{checked_nanos, validate_affine};
use crate::{MediaTimelineMapping, SyncError};
use mocap_core::{ClockId, ClockMapping, HostTime, TimestampKind};

/// Timestamp metadata without pixels or joint data; media values use nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameTimestamp {
    pub clock: ClockId,
    pub timestamp_ns: i64,
    pub kind: TimestampKind,
    /// Additional source-reported uncertainty in source-clock nanoseconds.
    pub uncertainty_ns: f64,
}

/// Timestamp-kind uncertainty budgets in host nanoseconds; defaults are policy estimates.
/// They require camera-specific validation before making exposure latency claims.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimestampUncertainty {
    pub sensor_ns: i64,
    pub driver_ns: i64,
    pub media_timeline_ns: i64,
    pub presentation_ns: i64,
    /// Large fallback budget, not a finite bound on unknown transport latency.
    pub unknown_ns: i64,
    pub mapping_max_age_ns: i64,
}

impl Default for TimestampUncertainty {
    fn default() -> Self {
        Self {
            sensor_ns: 1_000_000,
            driver_ns: 10_000_000,
            media_timeline_ns: 33_000_000,
            presentation_ns: 50_000_000,
            unknown_ns: 1_000_000_000,
            mapping_max_age_ns: 10_000_000_000,
        }
    }
}

/// Host frame estimate; `latency_unknown` forbids interpreting its budget as an E2E bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameTimeEstimate {
    pub time: HostTime,
    pub uncertainty_ns: i64,
    pub timestamp_kind: TimestampKind,
    pub latency_unknown: bool,
}

/// Composes timeline, host-clock, source, age and timestamp-kind uncertainties.
/// Media and presentation timestamps describe a pipeline timeline, not sensor exposure.
#[derive(Debug, Default)]
pub struct FrameTimeEstimator {
    policy: TimestampUncertainty,
}

impl FrameTimeEstimator {
    /// Configure positive timestamp budgets, ordered from sensor to unknown latency.
    pub fn new(policy: TimestampUncertainty) -> Result<Self, SyncError> {
        if policy.sensor_ns <= 0
            || policy.driver_ns < policy.sensor_ns
            || policy.media_timeline_ns < policy.driver_ns
            || policy.presentation_ns < policy.media_timeline_ns
            || policy.unknown_ns < policy.presentation_ns
            || policy.mapping_max_age_ns <= 0
        {
            return Err(SyncError::InvalidConfig);
        }
        Ok(Self { policy })
    }

    /// Estimate a host instant. Arrival timestamps always use the local receive instant.
    pub fn estimate(
        &self,
        timestamp: FrameTimestamp,
        arrival: HostTime,
        host: Option<&ClockMapping>,
        media: Option<&MediaTimelineMapping>,
    ) -> Result<FrameTimeEstimate, SyncError> {
        if !timestamp.uncertainty_ns.is_finite() || timestamp.uncertainty_ns < 0.0 {
            return Err(SyncError::InvalidTimestamp);
        }
        if timestamp.kind == TimestampKind::Arrival {
            let uncertainty = self.policy.unknown_ns as f64 + timestamp.uncertainty_ns;
            return Ok(FrameTimeEstimate {
                time: arrival,
                uncertainty_ns: checked_nanos(uncertainty.ceil(), true)?,
                timestamp_kind: timestamp.kind,
                latency_unknown: true,
            });
        }
        let host = host.ok_or(SyncError::MissingMapping)?;
        validate_affine(host.a, host.b_ns, host.uncertainty_ns)?;
        let age = i128::from(arrival.0) - i128::from(host.updated_at.0);
        if age < 0 || age > i128::from(self.policy.mapping_max_age_ns) {
            return Err(SyncError::StaleMapping);
        }
        let (device_ns, mut uncertainty, source_scale) =
            if timestamp.kind == TimestampKind::MediaTimeline {
                let media = media.ok_or(SyncError::MissingMapping)?;
                if timestamp.clock != media.media_clock || host.clock != media.device_clock {
                    return Err(SyncError::ClockMismatch);
                }
                let device_ns = media.to_device_ns(timestamp.timestamp_ns)?;
                let device_now = (arrival.0 as f64 - host.b_ns) / host.a;
                let media_age = device_now - media.updated_at_device_ns as f64;
                // A tiny negative difference can be explained by host mapping uncertainty.
                if media_age < -host.uncertainty_ns / host.a
                    || media_age > self.policy.mapping_max_age_ns as f64
                {
                    return Err(SyncError::StaleMapping);
                }
                let frame_distance = (device_ns as f64 - media.updated_at_device_ns as f64).abs();
                (
                    device_ns,
                    host.uncertainty_ns
                        + host.a.abs()
                            * (media.uncertainty_ns
                                + media_age.max(frame_distance).max(0.0) * MAX_DRIFT),
                    (host.a * media.a).abs(),
                )
            } else {
                if timestamp.clock != host.clock {
                    return Err(SyncError::ClockMismatch);
                }
                (timestamp.timestamp_ns, host.uncertainty_ns, host.a.abs())
            };
        let time = HostTime(checked_nanos(host.a * device_ns as f64 + host.b_ns, false)?);
        let frame_age = (i128::from(time.0) - i128::from(host.updated_at.0)).abs() as f64;
        uncertainty += (age as f64).max(frame_age) * MAX_DRIFT
            + timestamp.uncertainty_ns * source_scale
            + match timestamp.kind {
                TimestampKind::Sensor => self.policy.sensor_ns,
                TimestampKind::Driver => self.policy.driver_ns,
                TimestampKind::MediaTimeline => self.policy.media_timeline_ns,
                TimestampKind::PresentationEstimate => self.policy.presentation_ns,
                TimestampKind::Unknown | TimestampKind::Arrival => self.policy.unknown_ns,
            } as f64;
        Ok(FrameTimeEstimate {
            time,
            uncertainty_ns: checked_nanos(uncertainty.ceil(), true)?,
            timestamp_kind: timestamp.kind,
            latency_unknown: timestamp.kind == TimestampKind::Unknown,
        })
    }
}
