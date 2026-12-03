//! Host-to-device message path (calibration control and feedback).
//!
//! The link transport installs the sending function once it is running; until then
//! sends report `false`. Messages go only to an authenticated, approved device.
use mocap_core::DeviceId;
use mocap_protocol::pb::envelope::Body;
use std::sync::{Arc, RwLock};

type SendFn = dyn Fn(DeviceId, Body) -> bool + Send + Sync;

/// Cloneable handle shared by the engine and the transport integration.
#[derive(Clone, Default)]
pub(crate) struct DeviceSender(Arc<RwLock<Option<Box<SendFn>>>>);

impl DeviceSender {
    /// Install (or replace) the transport's reliable send function.
    #[allow(dead_code)]
    pub fn install(&self, send: Box<SendFn>) {
        if let Ok(mut slot) = self.0.write() {
            *slot = Some(send);
        }
    }

    /// Send one host-to-device body reliably; `false` if no link or the device is not connected.
    #[allow(dead_code)]
    pub fn send(&self, device: DeviceId, body: Body) -> bool {
        self.0
            .read()
            .ok()
            .and_then(|slot| slot.as_ref().map(|send| send(device, body)))
            .unwrap_or(false)
    }
}
