//! Minimal Windows ABI preflight before the safe ort wrapper initializes.

use crate::runtime::error;
use mocap_inference::InferenceError;
use std::path::Path;

#[cfg(windows)]
pub(crate) fn validate(path: &Path, expected: &str) -> Result<(), InferenceError> {
    use std::{
        ffi::{CStr, c_char, c_void},
        os::windows::ffi::OsStrExt,
    };

    #[repr(C)]
    struct ApiBase {
        get_api: unsafe extern "system" fn(u32) -> *const c_void,
        get_version_string: unsafe extern "system" fn() -> *const c_char,
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn LoadLibraryExW(name: *const u16, file: *mut c_void, flags: u32) -> *mut c_void;
        fn GetProcAddress(module: *mut c_void, name: *const c_char) -> *mut c_void;
        fn FreeLibrary(module: *mut c_void) -> i32;
    }
    struct Module(*mut c_void);
    impl Drop for Module {
        fn drop(&mut self) {
            // SAFETY: this guard owns one successful LoadLibraryExW reference.
            unsafe {
                FreeLibrary(self.0);
            }
        }
    }

    let name: Vec<u16> = path.as_os_str().encode_wide().chain(Some(0)).collect();
    // SAFETY: name is a terminated UTF-16 absolute path; no file handle is supplied.
    // LOAD_WITH_ALTERED_SEARCH_PATH (0x8) resolves dependencies beside this DLL.
    let module = unsafe { LoadLibraryExW(name.as_ptr(), std::ptr::null_mut(), 0x8) };
    if module.is_null() {
        return Err(error("cannot load configured runtime library"));
    }
    let module = Module(module);
    // SAFETY: module is live and the symbol name is terminated static storage.
    let symbol = unsafe { GetProcAddress(module.0, c"OrtGetApiBase".as_ptr()) };
    if symbol.is_null() {
        return Err(error("runtime library has no OrtGetApiBase"));
    }
    // SAFETY: the ONNX Runtime C API specifies this symbol and ApiBase layout.
    // The configured local native library is trusted code, as with ort::init_from.
    let getter: unsafe extern "system" fn() -> *const ApiBase =
        unsafe { std::mem::transmute(symbol) };
    // SAFETY: the resolved API getter takes no arguments and returns static data.
    let base = unsafe { getter() };
    if base.is_null() {
        return Err(error("runtime library returned no API base"));
    }
    // SAFETY: base is live for the lifetime of module; version string is static.
    let version = unsafe { ((*base).get_version_string)() };
    if version.is_null() {
        return Err(error("runtime library returned no version"));
    }
    // SAFETY: GetVersionString returns a terminated string under the C API contract.
    let version = unsafe { CStr::from_ptr(version) }
        .to_str()
        .map_err(|_| error("invalid runtime version string"))?;
    if version != expected {
        return Err(error("runtime DLL version differs from the pinned version"));
    }
    // SAFETY: querying API 24 is supported by the pinned release; the pointer is not dereferenced.
    if unsafe { ((*base).get_api)(24) }.is_null() {
        return Err(error("runtime library does not expose C API 24"));
    }
    Ok(())
}

#[cfg(not(windows))]
pub(crate) fn validate(_path: &Path, _expected: &str) -> Result<(), InferenceError> {
    Err(error(
        "dynamic runtime preflight currently supports Windows only",
    ))
}
