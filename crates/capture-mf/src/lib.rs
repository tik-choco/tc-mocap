//! Windows Media Foundation camera source.
//!
//! Capture runs on a dedicated MTA thread with asynchronous callbacks. No audio,
//! recording, inference, or network access is performed here.

#[cfg(windows)]
mod ffi;
#[cfg(any(windows, test))]
mod pure;

#[cfg(windows)]
use mocap_capture::ControlLocks;
use mocap_capture::{CameraDescriptor, CameraSource, CaptureError, CaptureMode, LatestFrame};
use mocap_core::{CameraKey, DeviceId};
#[cfg(windows)]
use std::sync::mpsc;
use std::sync::{Arc, Mutex};

/// Local-only device information. Intentionally has no serialization support.
#[derive(Clone)]
pub struct DeviceInfo {
    /// Enumeration position; may change after devices are added or removed.
    pub index: u32,
    /// OS-provided label for local display only.
    pub friendly_name: String,
    symbolic_link: String,
    stable_key: u64,
}

impl DeviceInfo {
    #[cfg(any(windows, test))]
    fn new(index: u32, friendly_name: String, symbolic_link: String) -> Self {
        // Fixed FNV-1a/64, independent of Rust's randomized or versioned hashers.
        // This is an identity key, not an authentication or secrecy mechanism.
        let stable_key = symbolic_link
            .as_bytes()
            .iter()
            .fold(0xcbf29ce484222325_u64, |hash, byte| {
                (hash ^ u64::from(*byte)).wrapping_mul(0x100000001b3)
            });
        Self {
            index,
            friendly_name,
            symbolic_link,
            stable_key,
        }
    }

    /// FNV-1a/64 identity, stable across enumeration reordering.
    pub fn stable_key(&self) -> u64 {
        self.stable_key
    }

    /// OS identifier for local use only. Never log or transmit this string.
    pub fn symbolic_link_local(&self) -> &str {
        &self.symbolic_link
    }

    /// Local camera identity; the fixed contract has only a 32-bit stream index.
    /// Applications must detect truncated-hash collisions using `stable_key`.
    pub fn camera_key(&self) -> CameraKey {
        CameraKey {
            device: DeviceId::LOCAL,
            index: self.stable_key as u32,
        }
    }
}

impl std::fmt::Debug for DeviceInfo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DeviceInfo")
            .field("index", &self.index)
            .finish_non_exhaustive()
    }
}

/// Enumerate devices. Use `try_list_devices` to distinguish failure from no devices.
pub fn list_devices() -> Vec<DeviceInfo> {
    try_list_devices().unwrap_or_default()
}

/// Enumerate video-only devices, preserving platform failures.
pub fn try_list_devices() -> Result<Vec<DeviceInfo>, CaptureError> {
    #[cfg(windows)]
    {
        let devices = ffi::on_mta(ffi::enumerate)?;
        validate_device_keys(&devices)?;
        Ok(devices)
    }
    #[cfg(not(windows))]
    {
        Err(unsupported())
    }
}

#[cfg(any(windows, test))]
fn validate_device_keys(devices: &[DeviceInfo]) -> Result<(), CaptureError> {
    for (index, device) in devices.iter().enumerate() {
        if devices[..index]
            .iter()
            .any(|other| other.camera_key() == device.camera_key())
        {
            return Err(CaptureError::Platform("local camera key collision".into()));
        }
    }
    Ok(())
}

#[cfg(not(windows))]
fn unsupported() -> CaptureError {
    CaptureError::Platform("unsupported platform".into())
}

/// Numeric capture diagnostics. No image contents or device identifiers are stored.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CaptureStats {
    /// Successfully published frames.
    pub frames: u64,
    /// Number of measured intervals between sample-bearing callbacks.
    pub callback_intervals: u64,
    /// Sum of those intervals, in nanoseconds.
    pub callback_interval_ns: u64,
    /// Frames with a plausible absolute device-driver timestamp.
    pub driver_timestamp_frames: u64,
    /// Frames that needed arrival-time fallback.
    pub arrival_timestamp_frames: u64,
    /// A callback reported an error, end of stream, or media-type change.
    pub lost: bool,
}

impl CaptureStats {
    /// Mean interval between sample-bearing callbacks, in milliseconds.
    pub fn mean_callback_interval_ms(self) -> Option<f64> {
        (self.callback_intervals != 0)
            .then(|| self.callback_interval_ns as f64 / self.callback_intervals as f64 / 1e6)
    }
}

/// Windows video capture source with one asynchronous reader per camera.
/// Call blocking lifecycle methods on a control thread, separate from OSC output.
pub struct MfCameraSource {
    #[cfg(windows)]
    device: DeviceInfo,
    descriptor: CameraDescriptor,
    stats: Arc<Mutex<CaptureStats>>,
    #[cfg(windows)]
    running: Option<Running>,
}

#[cfg(windows)]
struct Running {
    stop: mpsc::Sender<()>,
    worker: std::thread::JoinHandle<()>,
}

impl MfCameraSource {
    /// Select a currently enumerated device; does not start streaming.
    pub fn open(device: DeviceInfo) -> Result<Self, CaptureError> {
        #[cfg(not(windows))]
        {
            let _ = device;
            Err(unsupported())
        }
        #[cfg(windows)]
        {
            let descriptor = CameraDescriptor {
                key: device.camera_key(),
                name: device.friendly_name.clone(),
                active_mode: None,
                controls: ControlLocks::default(),
            };
            Ok(Self {
                device,
                descriptor,
                stats: Arc::default(),
                running: None,
            })
        }
    }

    /// Snapshot callback measurements and asynchronous device-loss state.
    pub fn stats(&self) -> CaptureStats {
        *self.stats.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Surface asynchronous stream failure through the capture contract.
    pub fn check_health(&self) -> Result<(), CaptureError> {
        if self.stats().lost {
            Err(CaptureError::DeviceLost)
        } else {
            Ok(())
        }
    }
}

impl CameraSource for MfCameraSource {
    fn descriptor(&self) -> CameraDescriptor {
        self.descriptor.clone()
    }

    fn modes(&self) -> Result<Vec<CaptureMode>, CaptureError> {
        #[cfg(windows)]
        {
            let device = self.device.clone();
            ffi::on_mta(move || ffi::modes(&device))
        }
        #[cfg(not(windows))]
        {
            Err(unsupported())
        }
    }

    fn start(
        &mut self,
        mode: CaptureMode,
        sink: LatestFrame,
    ) -> Result<CameraDescriptor, CaptureError> {
        #[cfg(not(windows))]
        {
            let _ = (mode, sink);
            Err(unsupported())
        }
        #[cfg(windows)]
        {
            self.stop();
            if sink.is_closed() {
                return Err(CaptureError::Platform("frame slot is closed".into()));
            }
            pure::validate_mode(mode)?;
            *self.stats.lock().unwrap_or_else(|e| e.into_inner()) = CaptureStats::default();
            let device = self.device.clone();
            let stats = self.stats.clone();
            let (ready_tx, ready_rx) = mpsc::sync_channel(1);
            let (stop, stopped) = mpsc::channel();
            let worker = std::thread::Builder::new()
                .name("camera-capture".into())
                .spawn(move || {
                    let session = ffi::Session::start(&device, mode, sink, stats);
                    match session {
                        Ok(session) => {
                            if ready_tx.send(Ok(session.descriptor())).is_ok() {
                                let _ = stopped.recv();
                            }
                            drop(session);
                        }
                        Err(error) => {
                            let _ = ready_tx.send(Err(error));
                        }
                    }
                })
                .map_err(|_| CaptureError::Platform("capture thread creation failed".into()))?;
            match ready_rx.recv() {
                Ok(Ok(descriptor)) => {
                    self.descriptor = descriptor.clone();
                    self.running = Some(Running { stop, worker });
                    Ok(descriptor)
                }
                result => {
                    let _ = worker.join();
                    match result {
                        Ok(Err(error)) => Err(error),
                        _ => Err(CaptureError::Platform("capture thread failed".into())),
                    }
                }
            }
        }
    }

    fn stop(&mut self) {
        #[cfg(windows)]
        if let Some(running) = self.running.take() {
            let _ = running.stop.send(());
            let _ = running.worker.join();
            self.descriptor.active_mode = None;
        }
    }
}

impl Drop for MfCameraSource {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn identity_is_independent_of_enumeration_order_and_debug_is_redacted() {
        let a = DeviceInfo::new(0, "camera".into(), "local-identifier".into());
        let b = DeviceInfo::new(9, "different label".into(), "local-identifier".into());
        assert_eq!(a.stable_key(), b.stable_key());
        assert_eq!(a.camera_key(), b.camera_key());
        assert_ne!(
            a.stable_key(),
            DeviceInfo::new(0, "camera".into(), "other".into()).stable_key()
        );
        assert!(!format!("{a:?}").contains("local-identifier"));
        assert!(!format!("{a:?}").contains("camera"));
    }

    #[test]
    fn stable_hash_has_a_fixed_algorithm_and_collisions_fail_closed() {
        assert_eq!(
            DeviceInfo::new(0, String::new(), "hello".into()).stable_key(),
            0xa430d84680aabd0b
        );
        let mut a = DeviceInfo::new(0, String::new(), "a".into());
        let mut b = DeviceInfo::new(1, String::new(), "b".into());
        a.stable_key = 42;
        b.stable_key = (1_u64 << 32) | 42;
        assert!(validate_device_keys(&[a.clone()]).is_ok());
        assert!(validate_device_keys(&[a, b]).is_err());
    }

    #[test]
    fn callback_interval_uses_only_measured_intervals() {
        assert_eq!(CaptureStats::default().mean_callback_interval_ms(), None);
        let stats = CaptureStats {
            callback_intervals: 3,
            callback_interval_ns: 50_000_000,
            ..CaptureStats::default()
        };
        assert!((stats.mean_callback_interval_ms().unwrap() - 50.0 / 3.0).abs() < 1e-9);
    }

    #[cfg(not(windows))]
    #[test]
    fn unsupported_platform_reports_an_explicit_error() {
        assert!(
            matches!(try_list_devices(), Err(CaptureError::Platform(message)) if message == "unsupported platform")
        );
        assert!(
            matches!(MfCameraSource::open(DeviceInfo::new(0, String::new(), String::new())), Err(CaptureError::Platform(message)) if message == "unsupported platform")
        );
        assert!(list_devices().is_empty());
    }
}
