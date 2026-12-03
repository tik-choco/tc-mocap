//! Numeric-only, in-memory diagnostics with no I/O or automatic recording.
//!
//! Snapshot types have a closed schema: numbers, fixed enums and numeric ids.
//! No free-form labels, maps, strings, coordinates, frame payloads or secrets are
//! accepted. JSON field names and enum names are fixed compile-time vocabulary.
//! Latencies end at OSC send; they do not measure downstream rendering latency.

use mocap_core::{CameraKey, ClockId, HostTime, TimestampKind};
use serde::{Serialize, Serializer};
use std::collections::{BTreeMap, VecDeque};

/// Saturating event counter.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Counter(u64);

impl Counter {
    /// Count one event.
    pub fn increment(&mut self) {
        self.add(1);
    }
    /// Count a batch without wrapping.
    pub fn add(&mut self, count: u64) {
        self.0 = self.0.saturating_add(count);
    }
    /// Read the cumulative event count.
    pub fn value(self) -> u64 {
        self.0
    }
}

/// Fixed logarithmic histogram of nonnegative integer values (latencies use ns).
/// Quantiles return bucket upper bounds; their resolution is at most a factor of two.
/// Empty distributions have zero count and zero summaries, not invented samples.
#[derive(Debug, Clone)]
pub struct Histogram {
    buckets: [u64; 65],
    count: u64,
    sum: u128,
    min: u64,
    max: u64,
}

impl Default for Histogram {
    fn default() -> Self {
        Self {
            buckets: [0; 65],
            count: 0,
            sum: 0,
            min: u64::MAX,
            max: 0,
        }
    }
}

impl Histogram {
    /// Observe a value using constant memory. A saturated histogram ignores further samples.
    pub fn record(&mut self, value: u64) {
        if self.count == u64::MAX {
            return;
        }
        let bucket = (u64::BITS - value.leading_zeros()) as usize;
        self.buckets[bucket] += 1;
        self.count += 1;
        self.sum += u128::from(value);
        self.min = self.min.min(value);
        self.max = self.max.max(value);
    }

    /// Return p50/p95/p99, extrema and mean in the original value units.
    pub fn snapshot(&self) -> HistogramSnapshot {
        HistogramSnapshot {
            count: self.count,
            min: if self.count == 0 { 0 } else { self.min },
            max: self.max,
            mean: if self.count == 0 {
                0.0
            } else {
                self.sum as f64 / self.count as f64
            },
            p50: self.percentile(50),
            p95: self.percentile(95),
            p99: self.percentile(99),
        }
    }

    fn percentile(&self, percent: u64) -> u64 {
        if self.count == 0 {
            return 0;
        }
        let rank = (u128::from(self.count) * u128::from(percent)).div_ceil(100) as u64;
        let mut cumulative = 0u64;
        for (index, count) in self.buckets.iter().enumerate() {
            cumulative += count;
            if cumulative >= rank {
                let upper = if index == 64 {
                    u64::MAX
                } else {
                    (1u64 << index) - 1
                };
                return upper.min(self.max);
            }
        }
        self.max
    }
}

/// Numeric distribution summary; quantiles are conservative log-bucket estimates.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct HistogramSnapshot {
    pub count: u64,
    pub min: u64,
    pub max: u64,
    #[serde(serialize_with = "serialize_finite")]
    pub mean: f64,
    pub p50: u64,
    pub p95: u64,
    pub p99: u64,
}

/// Bounded rolling event rate. The interval is `(now - window, now]`.
/// Rates count events per second, not an inferred frame rate from output frequency.
#[derive(Debug)]
pub struct RateMeter {
    window_ns: i64,
    times: VecDeque<i64>,
    last_now: Option<i64>,
}

impl Default for RateMeter {
    fn default() -> Self {
        Self::new(1_000_000_000).expect("positive constant rate window")
    }
}

impl RateMeter {
    /// Construct a rolling rate window. Invalid durations return `None`.
    pub fn new(window_ns: i64) -> Option<Self> {
        (window_ns > 0).then(|| Self {
            window_ns,
            times: VecDeque::new(),
            last_now: None,
        })
    }

    /// Record an event; clock reversal or capacity exhaustion is rejected explicitly.
    pub fn tick(&mut self, now: HostTime) -> bool {
        if !self.advance(now) || self.times.len() >= 65_536 {
            return false;
        }
        self.times.push_back(now.0);
        true
    }

    /// Return fps over the full window, including startup idle time. Reversal returns `None`.
    pub fn rate(&mut self, now: HostTime) -> Option<f64> {
        self.advance(now)
            .then(|| self.times.len() as f64 * 1e9 / self.window_ns as f64)
    }

    fn advance(&mut self, now: HostTime) -> bool {
        if self.last_now.is_some_and(|last| now.0 < last) {
            return false;
        }
        self.last_now = Some(now.0);
        let cutoff = i128::from(now.0) - i128::from(self.window_ns);
        while self
            .times
            .front()
            .is_some_and(|time| i128::from(*time) <= cutoff)
        {
            self.times.pop_front();
        }
        true
    }
}

/// Independently measured pipeline intervals; all endpoints must be on the host clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum LatencyStage {
    CaptureToInference,
    Inference,
    Network,
    Fusion,
    OscSend,
}

/// Per-camera stage distributions. Overlapping stages must not be summed as E2E latency.
#[derive(Debug, Default)]
pub struct StageLatency {
    capture_to_inference: Histogram,
    inference: Histogram,
    network: Histogram,
    fusion: Histogram,
    osc_send: Histogram,
    sensor_to_osc: Histogram,
}

impl StageLatency {
    /// Record an interval, rejecting reversed endpoints without overflow.
    /// Capture refers to the available frame timestamp; media time is not exposure time.
    pub fn record(&mut self, stage: LatencyStage, start: HostTime, end: HostTime) -> bool {
        let Ok(duration) = u64::try_from(i128::from(end.0) - i128::from(start.0)) else {
            return false;
        };
        match stage {
            LatencyStage::CaptureToInference => &mut self.capture_to_inference,
            LatencyStage::Inference => &mut self.inference,
            LatencyStage::Network => &mut self.network,
            LatencyStage::Fusion => &mut self.fusion,
            LatencyStage::OscSend => &mut self.osc_send,
        }
        .record(duration);
        true
    }

    /// Record a sensor-timestamp-to-OSC interval only when an exposure-like source exists.
    /// Hardware validation and clock uncertainty are still required for E2E claims.
    pub fn record_sensor_to_osc(
        &mut self,
        kind: TimestampKind,
        start: HostTime,
        end: HostTime,
    ) -> bool {
        if kind != TimestampKind::Sensor {
            return false;
        }
        let Ok(duration) = u64::try_from(i128::from(end.0) - i128::from(start.0)) else {
            return false;
        };
        self.sensor_to_osc.record(duration);
        true
    }

    /// Snapshot each independently measured distribution in nanoseconds.
    pub fn snapshot(&self) -> StageLatencySnapshot {
        StageLatencySnapshot {
            capture_to_inference_ns: self.capture_to_inference.snapshot(),
            inference_ns: self.inference.snapshot(),
            network_ns: self.network.snapshot(),
            fusion_ns: self.fusion.snapshot(),
            osc_send_ns: self.osc_send.snapshot(),
            sensor_to_osc_ns: self.sensor_to_osc.snapshot(),
        }
    }
}

/// Fixed-schema stage summaries in nanoseconds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct StageLatencySnapshot {
    pub capture_to_inference_ns: HistogramSnapshot,
    pub inference_ns: HistogramSnapshot,
    pub network_ns: HistogramSnapshot,
    pub fusion_ns: HistogramSnapshot,
    pub osc_send_ns: HistogramSnapshot,
    pub sensor_to_osc_ns: HistogramSnapshot,
}

/// Numeric-only camera snapshot; an id never expands into a user-assigned name.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CameraMetricsSnapshot {
    pub camera: CameraKey,
    #[serde(serialize_with = "serialize_finite")]
    pub capture_fps: f64,
    #[serde(serialize_with = "serialize_finite")]
    pub inference_fps: f64,
    pub dropped_frames: u64,
    pub rejected_samples: u64,
    pub stages: StageLatencySnapshot,
}

/// Fixed vocabulary for clock diagnostics, independent of transport details.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum ClockHealth {
    Unsynced,
    Converging,
    Locked,
    Unreliable,
}

/// Numeric clock evidence. Optional measurements use empty histograms, never JSON null.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ClockMetricsSnapshot {
    pub clock: ClockId,
    pub quality: ClockHealth,
    pub rtt_ns: HistogramSnapshot,
    pub uncertainty_ns: HistogramSnapshot,
    pub resets: u64,
    pub rejected_samples: u64,
}

/// JSON-safe aggregate metrics with no extension fields or arbitrary text payloads.
/// The type cannot store joints, images, names, addresses or invite secrets.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MetricsSnapshot {
    pub schema_version: u16,
    pub sampled_at_ns: i64,
    #[serde(serialize_with = "serialize_finite")]
    pub output_fps: f64,
    pub cameras: Vec<CameraMetricsSnapshot>,
    pub clocks: Vec<ClockMetricsSnapshot>,
}

impl MetricsSnapshot {
    /// Serialize the closed schema; non-finite manually supplied numbers are rejected.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string(self)
    }
}

fn serialize_finite<S: Serializer>(value: &f64, serializer: S) -> Result<S::Ok, S::Error> {
    if !value.is_finite() {
        return Err(serde::ser::Error::custom("non-finite metric"));
    }
    serializer.serialize_f64(*value)
}

/// In-memory camera collectors; no persistence or upload behavior is provided.
#[derive(Debug, Default)]
pub struct CameraMetrics {
    pub capture_rate: RateMeter,
    pub inference_rate: RateMeter,
    pub dropped_frames: Counter,
    pub rejected_samples: Counter,
    pub stages: StageLatency,
}

impl CameraMetrics {
    /// Snapshot at monotonic host time; reject clock reversal rather than inventing fps.
    pub fn snapshot(&mut self, camera: CameraKey, now: HostTime) -> Option<CameraMetricsSnapshot> {
        Some(CameraMetricsSnapshot {
            camera,
            capture_fps: self.capture_rate.rate(now)?,
            inference_fps: self.inference_rate.rate(now)?,
            dropped_frames: self.dropped_frames.value(),
            rejected_samples: self.rejected_samples.value(),
            stages: self.stages.snapshot(),
        })
    }
}

/// Camera-indexed numeric collectors. Removing a camera drops its diagnostic history.
#[derive(Debug, Default)]
pub struct Metrics {
    cameras: BTreeMap<CameraKey, CameraMetrics>,
    pub output_rate: RateMeter,
}

impl Metrics {
    /// Obtain the collector for a numeric camera id.
    pub fn camera_mut(&mut self, camera: CameraKey) -> &mut CameraMetrics {
        self.cameras.entry(camera).or_default()
    }
    /// Remove diagnostics on camera retirement.
    pub fn remove_camera(&mut self, camera: CameraKey) -> Option<CameraMetrics> {
        self.cameras.remove(&camera)
    }
    /// Snapshot numeric camera aggregates. Clock evidence may be supplied separately.
    pub fn snapshot(&mut self, now: HostTime) -> Option<MetricsSnapshot> {
        let output_fps = self.output_rate.rate(now)?;
        let cameras = self
            .cameras
            .iter_mut()
            .map(|(key, camera)| camera.snapshot(*key, now))
            .collect::<Option<Vec<_>>>()?;
        Some(MetricsSnapshot {
            schema_version: 1,
            sampled_at_ns: now.0,
            output_fps,
            cameras,
            clocks: Vec::new(),
        })
    }
}

#[cfg(test)]
mod tests;
