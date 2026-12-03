//! Local clock synchronization without network I/O or timestamp logging.
//!
//! Clock synchronization cannot establish camera exposure time. Media and
//! presentation timestamps retain separate, explicitly larger uncertainties.

mod estimator;
mod frame;
mod media;

pub use estimator::{
    ClockEstimate, ClockEvent, ClockQuality, ClockUpdate, FourTimestampSample, SampleMetrics,
    SyncConfig, SyncError, TimeSyncEstimator,
};
pub use frame::{FrameTimeEstimate, FrameTimeEstimator, FrameTimestamp, TimestampUncertainty};
pub use media::{
    MediaTimelineEstimator, MediaTimelineMapping, MediaTimelineUpdate, seconds_to_nanos,
};

#[cfg(test)]
mod tests;
