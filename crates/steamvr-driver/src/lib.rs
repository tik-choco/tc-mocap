//! SteamVR virtual trackers and loopback pose reporting for tc-mocap.

#[cfg(any(test, all(windows, target_env = "msvc")))]
mod pose;
#[cfg(any(test, all(windows, target_env = "msvc")))]
mod runtime;

#[cfg(all(windows, target_env = "msvc"))]
mod ffi {
    use crate::pose::{RawFrame, TrackerSample};
    use crate::runtime::Runtime;
    use mocap_steamvr_link::{DEFAULT_APP_PORT, DEFAULT_DRIVER_PORT};
    use std::ffi::{c_char, c_void};
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::ptr;

    // The provider owns this opaque handle. OpenVR serializes provider Init,
    // RunFrame and Cleanup. The I/O thread only borrows shared tracker state.
    #[repr(C)]
    struct Callbacks {
        start: extern "C" fn(i32, i32) -> *mut c_void,
        stop: extern "C" fn(*mut c_void),
        snapshot: extern "C" fn(*const c_void, *mut [TrackerSample; 3]),
        send: extern "C" fn(*mut c_void, *const RawFrame),
    }

    static CALLBACKS: Callbacks = Callbacks {
        start,
        stop,
        snapshot,
        send,
    };

    unsafe extern "C" {
        fn tc_mocap_factory(
            interface_name: *const c_char,
            return_code: *mut i32,
            callbacks: *const Callbacks,
        ) -> *mut c_void;
    }

    /// Look up the tc-mocap OpenVR provider using the SDK's factory ABI.
    /// OpenVR supplies a null or NUL-terminated name and an optional writable error code.
    #[allow(clippy::not_unsafe_ptr_arg_deref)] // The factory signature is part of the OpenVR ABI.
    #[unsafe(no_mangle)]
    pub extern "C" fn HmdDriverFactory(
        interface_name: *const c_char,
        return_code: *mut i32,
    ) -> *mut c_void {
        catch_unwind(|| {
            // SAFETY: OpenVR supplies the factory arguments and CALLBACKS has static lifetime.
            unsafe { tc_mocap_factory(interface_name, return_code, &CALLBACKS) }
        })
        .unwrap_or(ptr::null_mut())
    }

    fn port(value: i32, default: u16) -> u16 {
        u16::try_from(value)
            .ok()
            .filter(|&port| port != 0)
            .unwrap_or(default)
    }

    extern "C" fn start(driver_port: i32, app_port: i32) -> *mut c_void {
        catch_unwind(|| {
            let driver_port = port(driver_port, DEFAULT_DRIVER_PORT);
            let app_port = port(app_port, DEFAULT_APP_PORT);
            Runtime::start(driver_port, app_port).map_or(ptr::null_mut(), |runtime| {
                Box::into_raw(Box::new(runtime)).cast()
            })
        })
        .unwrap_or(ptr::null_mut())
    }

    extern "C" fn stop(runtime: *mut c_void) {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            if !runtime.is_null() {
                // SAFETY: Cleanup gives us back the single owned pointer from start.
                drop(unsafe { Box::from_raw(runtime.cast::<Runtime>()) });
            }
        }));
    }

    extern "C" fn snapshot(runtime: *const c_void, output: *mut [TrackerSample; 3]) {
        let samples = catch_unwind(|| {
            // SAFETY: RunFrame supplies a live Runtime pointer or null.
            unsafe { runtime.cast::<Runtime>().as_ref() }.map(Runtime::snapshot)
        })
        .ok()
        .flatten()
        .unwrap_or([TrackerSample::new(None, false); 3]);
        if !output.is_null() {
            // SAFETY: The shim supplies writable storage for exactly three TrackerSamples.
            unsafe { output.write(samples) };
        }
    }

    extern "C" fn send(runtime: *mut c_void, raw: *const RawFrame) {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            // SAFETY: RunFrame exclusively accesses its live Runtime and lends a RawFrame.
            if let (Some(runtime), Some(raw)) =
                unsafe { (runtime.cast::<Runtime>().as_mut(), raw.as_ref()) }
            {
                runtime.send(raw);
            }
        }));
    }
}
