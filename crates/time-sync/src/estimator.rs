use mocap_core::{ClockId, ClockMapping, HostTime};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};

/// Maximum accepted clock drift, in parts per million.
pub(crate) const MAX_DRIFT: f64 = 500.0e-6;

/// Four timestamps of one completed, authenticated clock exchange, in nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FourTimestampSample {
    pub clock: ClockId,
    pub t1: HostTime,
    pub t2_ns: i64,
    pub t3_ns: i64,
    pub t4: HostTime,
}

/// Nominal host-minus-device offset and RTT; device processing time is excluded.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SampleMetrics {
    pub offset_ns: f64,
    pub rtt_ns: f64,
}

impl FourTimestampSample {
    /// Validate ordering and RTT without overflowing on hostile integer inputs.
    pub fn metrics(self, max_rtt_ns: i64) -> Result<SampleMetrics, SyncError> {
        let host_elapsed = i128::from(self.t4.0) - i128::from(self.t1.0);
        let device_elapsed = i128::from(self.t3_ns) - i128::from(self.t2_ns);
        if host_elapsed < 0 || device_elapsed < 0 {
            return Err(SyncError::TimestampOrder);
        }
        let rtt = host_elapsed - device_elapsed;
        if rtt < 0 || max_rtt_ns <= 0 || rtt > i128::from(max_rtt_ns) {
            return Err(SyncError::InvalidRtt);
        }
        // Bound the entire exchange as well: unbounded device processing is not
        // a useful synchronization sample, even if its nominal RTT is small.
        if host_elapsed > i128::from(max_rtt_ns) * 2 {
            return Err(SyncError::InvalidRtt);
        }
        let offset = ((i128::from(self.t1.0) - i128::from(self.t2_ns))
            + (i128::from(self.t4.0) - i128::from(self.t3_ns))) as f64
            * 0.5;
        Ok(SampleMetrics {
            offset_ns: offset,
            rtt_ns: rtt as f64,
        })
    }
}

/// Clock readiness; callers should exclude unreliable clocks from fusion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClockQuality {
    Unsynced,
    Converging,
    Locked,
    Unreliable,
}

/// A discontinuity invalidates all mappings and dependent frame histories.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClockEvent {
    Reset { clock: ClockId },
}

/// Bounded-window policy; all durations are nanoseconds.
#[derive(Debug, Clone, Copy)]
pub struct SyncConfig {
    pub window_size: usize,
    pub low_rtt_fraction: f64,
    pub minimum_selected: usize,
    pub lock_samples: usize,
    pub lock_span_ns: i64,
    pub max_rtt_ns: i64,
    pub jump_threshold_ns: i64,
    pub max_uncertainty_ns: f64,
    pub stale_after_ns: i64,
}

impl Default for SyncConfig {
    fn default() -> Self {
        Self {
            window_size: 128,
            low_rtt_fraction: 0.25,
            minimum_selected: 4,
            lock_samples: 8,
            lock_span_ns: 2_000_000_000,
            max_rtt_ns: 1_000_000_000,
            jump_threshold_ns: 250_000_000,
            max_uncertainty_ns: 20_000_000.0,
            stale_after_ns: 10_000_000_000,
        }
    }
}

impl SyncConfig {
    pub(crate) fn validate(self) -> Result<Self, SyncError> {
        if !(2..=1024).contains(&self.window_size)
            || !self.low_rtt_fraction.is_finite()
            || !(0.0..=1.0).contains(&self.low_rtt_fraction)
            || self.low_rtt_fraction == 0.0
            || self.minimum_selected < 2
            || self.minimum_selected > self.window_size
            || self.lock_samples < self.minimum_selected
            || self.lock_samples > self.window_size
            || self.lock_span_ns <= 0
            || self.max_rtt_ns <= 0
            || self.jump_threshold_ns <= 0
            || !self.max_uncertainty_ns.is_finite()
            || self.max_uncertainty_ns <= 0.0
            || self.stale_after_ns <= 0
        {
            return Err(SyncError::InvalidConfig);
        }
        Ok(self)
    }
}

/// Invalid samples never silently become usable timestamps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum SyncError {
    #[error("invalid synchronization configuration")]
    InvalidConfig,
    #[error("timestamps are reversed")]
    TimestampOrder,
    #[error("RTT is negative or excessive")]
    InvalidRtt,
    #[error("exchange is stale or reordered")]
    StaleSample,
    #[error("timestamp or uncertainty is invalid or out of range")]
    InvalidTimestamp,
    #[error("clock mapping is missing")]
    MissingMapping,
    #[error("clock ids do not match")]
    ClockMismatch,
    #[error("clock mapping is unreliable")]
    UnreliableMapping,
    #[error("clock mapping is stale")]
    StaleMapping,
}

/// Mapping and numeric evidence at a requested host instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockEstimate {
    pub mapping: Option<ClockMapping>,
    pub quality: ClockQuality,
    pub drift_excessive: bool,
    pub selected_samples: usize,
    pub window_samples: usize,
    pub residual_spread_ns: f64,
}

/// Result of accepting one exchange, including a possible clock reset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockUpdate {
    pub sample: SampleMetrics,
    pub estimate: ClockEstimate,
    pub event: Option<ClockEvent>,
}

/// Independent sliding windows keyed by remote clock id; performs no I/O.
#[derive(Debug, Default)]
pub struct TimeSyncEstimator {
    config: SyncConfig,
    clocks: BTreeMap<ClockId, AffineWindow>,
}

impl TimeSyncEstimator {
    /// Construct a validated estimator policy.
    pub fn new(config: SyncConfig) -> Result<Self, SyncError> {
        Ok(Self {
            config: config.validate()?,
            clocks: BTreeMap::new(),
        })
    }

    /// Accept a sample; reordered exchanges are rejected rather than mistaken for resets.
    pub fn observe(&mut self, sample: FourTimestampSample) -> Result<ClockUpdate, SyncError> {
        let metrics = sample.metrics(self.config.max_rtt_ns)?;
        let point = Point {
            x: midpoint(sample.t2_ns, sample.t3_ns),
            y: midpoint(sample.t1.0, sample.t4.0),
            radius: (metrics.rtt_ns * 0.5
                + (i128::from(sample.t3_ns) - i128::from(sample.t2_ns)) as f64 * MAX_DRIFT * 0.5)
                .max(1.0),
            rank: metrics.rtt_ns,
            order: sample.t1.0,
            updated: sample.t4.0,
        };
        let window = self.clocks.entry(sample.clock).or_default();
        let reset = window.push(point, self.config)?;
        Ok(ClockUpdate {
            sample: metrics,
            estimate: window.estimate(sample.clock, sample.t4, self.config),
            event: reset.then_some(ClockEvent::Reset {
                clock: sample.clock,
            }),
        })
    }

    /// Read a mapping, growing uncertainty with age and marking stale clocks unreliable.
    pub fn estimate(&self, clock: ClockId, now: HostTime) -> ClockEstimate {
        self.clocks
            .get(&clock)
            .map_or_else(unsynced, |window| window.estimate(clock, now, self.config))
    }

    /// Invalidate a clock on reconnect; callers must also clear dependent media mappings.
    pub fn reset(&mut self, clock: ClockId) -> ClockEvent {
        self.clocks.remove(&clock);
        ClockEvent::Reset { clock }
    }
}

fn unsynced() -> ClockEstimate {
    ClockEstimate {
        mapping: None,
        quality: ClockQuality::Unsynced,
        drift_excessive: false,
        selected_samples: 0,
        window_samples: 0,
        residual_spread_ns: 0.0,
    }
}

pub(crate) fn midpoint(a: i64, b: i64) -> f64 {
    (i128::from(a) + i128::from(b)) as f64 * 0.5
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Point {
    pub x: f64,
    pub y: f64,
    pub radius: f64,
    pub rank: f64,
    pub order: i64,
    pub updated: i64,
}

#[derive(Debug, Default)]
pub(crate) struct AffineWindow {
    points: VecDeque<Point>,
}

impl AffineWindow {
    pub(crate) fn push(&mut self, point: Point, config: SyncConfig) -> Result<bool, SyncError> {
        let mut reset = false;
        if let Some(previous) = self.points.back() {
            if point.order <= previous.order || point.updated <= previous.updated {
                return Err(SyncError::StaleSample);
            }
            let dx = point.x - previous.x;
            let dy = point.y - previous.y;
            let tolerance = config.jump_threshold_ns as f64
                + point.radius
                + previous.radius
                + dy.abs() * MAX_DRIFT;
            reset = dx <= 0.0 || (dx - dy).abs() > tolerance;
        }
        if reset {
            self.points.clear();
        }
        self.points.push_back(point);
        if self.points.len() > config.window_size {
            self.points.pop_front();
        }
        Ok(reset)
    }

    pub(crate) fn estimate(
        &self,
        clock: ClockId,
        now: HostTime,
        config: SyncConfig,
    ) -> ClockEstimate {
        let Some(last) = self.points.back() else {
            return unsynced();
        };
        let mut selected: Vec<_> = self.points.iter().copied().collect();
        // On equal RTT prefer recent measurements to avoid stale convergence.
        selected.sort_by(|a, b| a.rank.total_cmp(&b.rank).then(b.order.cmp(&a.order)));
        let count = ((selected.len() as f64 * config.low_rtt_fraction).ceil() as usize)
            .max(config.minimum_selected)
            .min(selected.len());
        selected.truncate(count);
        selected.sort_by(|a, b| a.x.total_cmp(&b.x));
        let origin = selected[0];
        let span = selected[count - 1].x - origin.x;
        // Centre subtraction keeps regression stable for long-running clocks.
        let mut slopes = Vec::with_capacity(count * (count - 1) / 2);
        if count >= config.minimum_selected && span >= config.lock_span_ns as f64 {
            for (i, left) in selected.iter().enumerate() {
                for right in &selected[i + 1..] {
                    let dx = right.x - left.x;
                    if dx > 0.0 {
                        slopes.push((right.y - left.y) / dx);
                    }
                }
            }
        }
        let a = if slopes.is_empty() {
            1.0
        } else {
            median(&mut slopes)
        };
        let mut offsets: Vec<_> = selected
            .iter()
            .map(|p| (p.y - origin.y) - a * (p.x - origin.x))
            .collect();
        let centred_b = median(&mut offsets);
        let b_ns = origin.y - a * origin.x + centred_b;
        // A maximum residual is deliberately conservative. RTT filtering and the
        // median fit resist outliers; outliers still lower uncertainty quality.
        let residual = selected
            .iter()
            .map(|p| ((p.y - origin.y) - a * (p.x - origin.x) - centred_b).abs())
            .fold(0.0, f64::max);
        let radius = selected.iter().map(|p| p.radius).fold(1.0, f64::max);
        let age = (i128::from(now.0) - i128::from(last.updated)).max(0) as f64;
        // During convergence include the possible unestimated drift across the window.
        let convergence = if slopes.is_empty() {
            span * MAX_DRIFT
        } else {
            0.0
        };
        let extrapolation = (last.x - selected[count - 1].x).max(0.0) * MAX_DRIFT;
        let rounding = selected
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()))
            .fold(last.x.abs().max(last.y.abs()), f64::max)
            * f64::EPSILON
            * 8.0;
        let uncertainty_ns =
            radius + residual + convergence + extrapolation + age * MAX_DRIFT + rounding + 1.0;
        let drift_excessive = !a.is_finite() || a <= 0.0 || (a - 1.0).abs() > MAX_DRIFT;
        let quality = if drift_excessive
            || uncertainty_ns > config.max_uncertainty_ns
            || age > config.stale_after_ns as f64
            || now.0 < last.updated
        {
            ClockQuality::Unreliable
        } else if count >= config.lock_samples && span >= config.lock_span_ns as f64 {
            ClockQuality::Locked
        } else {
            ClockQuality::Converging
        };
        ClockEstimate {
            mapping: Some(ClockMapping {
                clock,
                a,
                b_ns,
                uncertainty_ns,
                updated_at: HostTime(last.updated),
            }),
            quality,
            drift_excessive,
            selected_samples: count,
            window_samples: self.points.len(),
            residual_spread_ns: residual,
        }
    }
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    let mid = values.len() / 2;
    if values.len().is_multiple_of(2) {
        (values[mid - 1] + values[mid]) * 0.5
    } else {
        values[mid]
    }
}
