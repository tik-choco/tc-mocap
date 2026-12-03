use serde::{Deserialize, Serialize};
use std::sync::OnceLock;
use std::time::Instant;

/// Host monotonic time in nanoseconds since an arbitrary process-local origin.
/// Never compare with device clocks or OSC bundle times without a [`ClockMapping`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct HostTime(pub i64);

impl HostTime {
    pub const fn from_nanos(ns: i64) -> Self {
        Self(ns)
    }
    pub fn from_secs_f64(s: f64) -> Self {
        Self((s * 1e9).round() as i64)
    }
    pub const fn as_nanos(self) -> i64 {
        self.0
    }
    pub fn as_secs_f64(self) -> f64 {
        self.0 as f64 * 1e-9
    }
    /// `self - earlier` in seconds.
    pub fn secs_since(self, earlier: HostTime) -> f64 {
        (self.0 - earlier.0) as f64 * 1e-9
    }
    pub fn add_secs(self, s: f64) -> Self {
        Self(self.0 + (s * 1e9).round() as i64)
    }
}

/// Source of [`HostTime`]. Shared origin per process.
pub struct HostClock;

impl HostClock {
    pub fn now() -> HostTime {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        let origin = *ORIGIN.get_or_init(Instant::now);
        HostTime(origin.elapsed().as_nanos() as i64)
    }
}

/// Identifies one remote monotonic clock (e.g. a phone's `performance.now()` timeline
/// or its video media timeline). Distinct timelines on one device get distinct ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ClockId(pub u64);

/// Where a frame timestamp came from. Only `Sensor` approximates exposure time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u8)]
pub enum TimestampKind {
    Unknown = 0,
    Sensor = 1,
    Driver = 2,
    MediaTimeline = 3,
    PresentationEstimate = 4,
    /// Time the host received the data; worst case, includes transport latency.
    Arrival = 5,
}

/// Affine mapping `T_host = a * T_device + b` with an uncertainty bound.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ClockMapping {
    pub clock: ClockId,
    /// Drift factor (dimensionless, ~1.0).
    pub a: f64,
    /// Offset in nanoseconds.
    pub b_ns: f64,
    /// One-sided uncertainty of the mapped time, nanoseconds. Never zero for remote clocks.
    pub uncertainty_ns: f64,
    /// Host time at which the mapping was last updated.
    pub updated_at: HostTime,
}

impl ClockMapping {
    pub fn to_host(&self, device_ns: i64) -> HostTime {
        HostTime((self.a * device_ns as f64 + self.b_ns).round() as i64)
    }
    pub fn to_device(&self, host: HostTime) -> i64 {
        ((host.0 as f64 - self.b_ns) / self.a).round() as i64
    }
}
