use crate::estimator::{AffineWindow, Point};
use crate::{ClockEvent, ClockQuality, SyncConfig, SyncError};
use mocap_core::{ClockId, ClockMapping, HostTime};

/// Convert finite, nonnegative media seconds to nanoseconds without saturation.
pub fn seconds_to_nanos(seconds: f64) -> Result<i64, SyncError> {
    checked_nanos(seconds * 1e9, true)
}

pub(crate) fn checked_nanos(ns: f64, nonnegative: bool) -> Result<i64, SyncError> {
    // The upper comparison is strict because i64::MAX rounds to 2^63 as f64.
    if !ns.is_finite()
        || ns < i64::MIN as f64
        || ns >= -(i64::MIN as f64)
        || (nonnegative && ns < 0.0)
    {
        return Err(SyncError::InvalidTimestamp);
    }
    Ok(ns.round() as i64)
}

/// Media-to-device affine mapping; media/presentation time is not exposure time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MediaTimelineMapping {
    pub media_clock: ClockId,
    pub device_clock: ClockId,
    /// Dimensionless rate; the input media seconds are converted to nanoseconds first.
    pub a: f64,
    pub b_ns: f64,
    /// One-sided uncertainty on the device clock, in nanoseconds.
    pub uncertainty_ns: f64,
    pub updated_at_device_ns: i64,
    pub quality: ClockQuality,
}

impl MediaTimelineMapping {
    /// Map media seconds to device time, retaining the separate clock origin.
    pub fn to_device(&self, media_seconds: f64) -> Result<i64, SyncError> {
        self.to_device_ns(seconds_to_nanos(media_seconds)?)
    }

    /// Map wire-format media nanoseconds to device time.
    pub fn to_device_ns(&self, media_ns: i64) -> Result<i64, SyncError> {
        validate_affine(self.a, self.b_ns, self.uncertainty_ns)?;
        if matches!(
            self.quality,
            ClockQuality::Unsynced | ClockQuality::Unreliable
        ) {
            return Err(SyncError::UnreliableMapping);
        }
        if media_ns < 0 {
            return Err(SyncError::InvalidTimestamp);
        }
        checked_nanos(self.a * media_ns as f64 + self.b_ns, false)
    }

    /// Compose independent uncertainty radii by addition, not root-sum-square.
    pub fn compose(&self, host: &ClockMapping) -> Result<ClockMapping, SyncError> {
        if host.clock != self.device_clock {
            return Err(SyncError::ClockMismatch);
        }
        validate_affine(self.a, self.b_ns, self.uncertainty_ns)?;
        validate_affine(host.a, host.b_ns, host.uncertainty_ns)?;
        if matches!(
            self.quality,
            ClockQuality::Unsynced | ClockQuality::Unreliable
        ) {
            return Err(SyncError::UnreliableMapping);
        }
        Ok(ClockMapping {
            clock: self.media_clock,
            a: host.a * self.a,
            b_ns: host.a * self.b_ns + host.b_ns,
            uncertainty_ns: host.uncertainty_ns + host.a.abs() * self.uncertainty_ns,
            updated_at: host.updated_at,
        })
    }
}

pub(crate) fn validate_affine(a: f64, b: f64, uncertainty: f64) -> Result<(), SyncError> {
    if !a.is_finite() || !b.is_finite() || !uncertainty.is_finite() || uncertainty <= 0.0 {
        return Err(SyncError::InvalidTimestamp);
    }
    if a <= 0.0 || (a - 1.0).abs() > crate::estimator::MAX_DRIFT {
        return Err(SyncError::UnreliableMapping);
    }
    Ok(())
}

/// One accepted media/device correspondence and a possible media restart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MediaTimelineUpdate {
    pub mapping: MediaTimelineMapping,
    pub event: Option<ClockEvent>,
}

/// Fits bounded media/device correspondences with the same low-delay robust estimator.
#[derive(Debug)]
pub struct MediaTimelineEstimator {
    media_clock: ClockId,
    device_clock: ClockId,
    config: SyncConfig,
    window: AffineWindow,
}

impl MediaTimelineEstimator {
    /// Create a separate timeline; distinct timelines must use distinct ids.
    pub fn new(
        media_clock: ClockId,
        device_clock: ClockId,
        config: SyncConfig,
    ) -> Result<Self, SyncError> {
        if media_clock == device_clock {
            return Err(SyncError::ClockMismatch);
        }
        Ok(Self {
            media_clock,
            device_clock,
            config: config.validate()?,
            window: AffineWindow::default(),
        })
    }

    /// Observe a correspondence with its measurement uncertainty, not an exposure claim.
    /// Device time must increase; media seeks/restarts generate a reset event.
    pub fn observe(
        &mut self,
        media_seconds: f64,
        device_ns: i64,
        uncertainty_ns: f64,
    ) -> Result<MediaTimelineUpdate, SyncError> {
        let media_ns = seconds_to_nanos(media_seconds)?;
        if !uncertainty_ns.is_finite()
            || uncertainty_ns < 0.0
            || uncertainty_ns > self.config.max_rtt_ns as f64
        {
            return Err(SyncError::InvalidTimestamp);
        }
        let reset = self.window.push(
            Point {
                x: media_ns as f64,
                y: device_ns as f64,
                radius: uncertainty_ns.max(1.0),
                rank: uncertainty_ns,
                order: device_ns,
                updated: device_ns,
            },
            self.config,
        )?;
        let mapping = self.mapping(device_ns).ok_or(SyncError::MissingMapping)?;
        Ok(MediaTimelineUpdate {
            mapping,
            event: reset.then_some(ClockEvent::Reset {
                clock: self.media_clock,
            }),
        })
    }

    /// Return a media mapping with uncertainty aged on its destination device clock.
    pub fn mapping(&self, device_now_ns: i64) -> Option<MediaTimelineMapping> {
        let estimate = self
            .window
            .estimate(self.media_clock, HostTime(device_now_ns), self.config);
        estimate.mapping.map(|mapping| MediaTimelineMapping {
            media_clock: self.media_clock,
            device_clock: self.device_clock,
            a: mapping.a,
            b_ns: mapping.b_ns,
            uncertainty_ns: mapping.uncertainty_ns,
            updated_at_device_ns: mapping.updated_at.0,
            quality: estimate.quality,
        })
    }

    /// Invalidate the timeline after a device clock reset or reconnect.
    pub fn reset(&mut self) -> ClockEvent {
        self.window = AffineWindow::default();
        ClockEvent::Reset {
            clock: self.media_clock,
        }
    }
}
