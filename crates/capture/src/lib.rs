//! `CameraSource` trait, frames and frame timestamps.
//!
//! A source delivers frames through a bounded "latest frame" slot owned by the consumer.
//! Capture threads must never run inference synchronously.

use bytes::Bytes;
use mocap_core::{CameraKey, HostTime, ImageSize, TimestampKind};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Condvar, Mutex};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PixelFormat {
    Nv12,
    Yuy2,
    Bgra8,
    Rgb8,
    Mjpeg,
}

#[derive(Debug, Clone)]
pub struct Frame {
    pub camera: CameraKey,
    pub sequence: u64,
    /// Best available capture time on the host clock.
    pub timestamp: HostTime,
    pub timestamp_kind: TimestampKind,
    /// Host time the frame was handed to the consumer (for latency accounting).
    pub delivered_at: HostTime,
    pub size: ImageSize,
    pub format: PixelFormat,
    /// Row stride in bytes for the first plane.
    pub stride: u32,
    pub data: Bytes,
}

/// A capture mode the device reports as available.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct CaptureMode {
    pub size: ImageSize,
    pub format: PixelFormat,
    /// Frame rate as a rational number.
    pub fps_num: u32,
    pub fps_den: u32,
}

/// Camera controls that could be locked (or not) on this device. Unsupported controls
/// are recorded as constraints, never silently assumed fixed.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControlLocks {
    pub exposure_locked: Option<bool>,
    pub focus_locked: Option<bool>,
    pub white_balance_locked: Option<bool>,
    pub stabilization_disabled: Option<bool>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraDescriptor {
    pub key: CameraKey,
    /// Human-readable name from the OS; local display only, never sent off the PC.
    pub name: String,
    /// The mode actually negotiated (not merely requested).
    pub active_mode: Option<CaptureMode>,
    pub controls: ControlLocks,
}

#[derive(Debug, thiserror::Error)]
pub enum CaptureError {
    #[error("device not found: {0}")]
    NotFound(String),
    #[error("requested mode unsupported")]
    UnsupportedMode,
    #[error("device lost")]
    DeviceLost,
    #[error("platform error: {0}")]
    Platform(String),
}

/// Single-slot mailbox: a newer frame replaces an unconsumed older one (queue depth 1).
#[derive(Clone, Default)]
pub struct LatestFrame {
    inner: Arc<(Mutex<LatestState>, Condvar)>,
}

#[derive(Default)]
struct LatestState {
    frame: Option<Frame>,
    dropped: u64,
    closed: bool,
}

impl LatestFrame {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn publish(&self, frame: Frame) {
        let (lock, cv) = &*self.inner;
        let mut s = lock.lock().unwrap();
        if s.frame.replace(frame).is_some() {
            s.dropped += 1;
        }
        cv.notify_one();
    }
    pub fn take(&self) -> Option<Frame> {
        self.inner.0.lock().unwrap().frame.take()
    }
    /// Blocks until a frame is available, the timeout elapses, or the slot is closed.
    pub fn wait_take(&self, timeout: std::time::Duration) -> Option<Frame> {
        let (lock, cv) = &*self.inner;
        let s = lock.lock().unwrap();
        let (mut s, _) = cv
            .wait_timeout_while(s, timeout, |s| s.frame.is_none() && !s.closed)
            .unwrap();
        s.frame.take()
    }
    pub fn close(&self) {
        let (lock, cv) = &*self.inner;
        lock.lock().unwrap().closed = true;
        cv.notify_all();
    }
    pub fn is_closed(&self) -> bool {
        self.inner.0.lock().unwrap().closed
    }
    /// Frames replaced before being consumed.
    pub fn dropped(&self) -> u64 {
        self.inner.0.lock().unwrap().dropped
    }
}

pub trait CameraSource: Send {
    fn descriptor(&self) -> CameraDescriptor;
    fn modes(&self) -> Result<Vec<CaptureMode>, CaptureError>;
    /// Start delivering frames into `sink` from a capture-owned thread/callback.
    fn start(
        &mut self,
        mode: CaptureMode,
        sink: LatestFrame,
    ) -> Result<CameraDescriptor, CaptureError>;
    /// Stop and release the device. Idempotent.
    fn stop(&mut self);
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::DeviceId;

    fn frame(seq: u64) -> Frame {
        Frame {
            camera: CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            },
            sequence: seq,
            timestamp: HostTime(0),
            timestamp_kind: TimestampKind::Driver,
            delivered_at: HostTime(0),
            size: ImageSize {
                width: 2,
                height: 2,
            },
            format: PixelFormat::Rgb8,
            stride: 6,
            data: Bytes::from_static(&[0; 12]),
        }
    }

    #[test]
    fn latest_frame_keeps_newest_and_counts_drops() {
        let slot = LatestFrame::new();
        slot.publish(frame(1));
        slot.publish(frame(2));
        assert_eq!(slot.take().unwrap().sequence, 2);
        assert_eq!(slot.dropped(), 1);
        assert!(slot.take().is_none());
    }
}
