//! Windows COM/Media Foundation boundary. All handwritten unsafe code lives here.

use crate::{CaptureStats, DeviceInfo, pure};
use mocap_capture::{
    CameraDescriptor, CaptureError, CaptureMode, ControlLocks, Frame, LatestFrame, PixelFormat,
};
use mocap_core::{HostClock, HostTime, TimestampKind};
use std::sync::{Arc, Mutex, Weak};
use windows::Win32::Foundation::{E_FAIL, E_NOINTERFACE, E_NOTIMPL};
use windows::Win32::Media::{DirectShow::*, MediaFoundation::*};
use windows::Win32::System::Com::{
    COINIT_MULTITHREADED, CoInitializeEx, CoTaskMemFree, CoUninitialize,
};
use windows::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};
use windows_core::{GUID, HRESULT, Interface, PWSTR, Ref, implement};

const VIDEO_STREAM: u32 = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;
const ALL_STREAMS: u32 = MF_SOURCE_READER_ALL_STREAMS.0 as u32;

fn platform(operation: &str, error: windows_core::Error) -> CaptureError {
    // HRESULT only: localized OS messages may contain identifying strings.
    CaptureError::Platform(format!(
        "{operation}: HRESULT 0x{:08x}",
        error.code().0 as u32
    ))
}

fn invalid() -> windows_core::Error {
    windows_core::Error::from_hresult(E_FAIL)
}

fn clock_mapping() -> Result<pure::TimestampMapping, CaptureError> {
    let mut frequency = 0;
    // SAFETY: Windows supplies a fixed QPC frequency to a valid output pointer.
    unsafe { QueryPerformanceFrequency(&mut frequency) }
        .map_err(|e| platform("QPC frequency", e))?;
    let before = HostClock::now();
    let mut counter = 0;
    // SAFETY: valid output storage. Instant uses the same QPC on Windows.
    unsafe { QueryPerformanceCounter(&mut counter) }.map_err(|e| platform("QPC clock", e))?;
    let after = HostClock::now();
    // SDK mfidl.h only declares MFGetSystemTime/MFTIME, without documenting its
    // epoch. Measure QPC explicitly instead of inferring an epoch from that API.
    // mfapi.h MetadataTimeStamps::Device documents QPC timestamps in 100 ns.
    let ticks = pure::qpc_100ns(counter, frequency)
        .ok_or_else(|| CaptureError::Platform("invalid QPC reference".into()))?;
    Ok(pure::TimestampMapping::measured(ticks, before, after))
}

/// Balanced COM and MF lifetime on a dedicated, non-work-queue MTA thread.
struct Runtime;

impl Runtime {
    fn new() -> Result<Self, CaptureError> {
        // SAFETY: called only on a fresh thread, with matched uninitialization.
        unsafe {
            CoInitializeEx(None, COINIT_MULTITHREADED)
                .ok()
                .map_err(|e| platform("COM startup", e))?;
            // No socket stack is needed by a local video capture source.
            if let Err(e) = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET) {
                CoUninitialize();
                return Err(platform("MF startup", e));
            }
        }
        Ok(Self)
    }
}

impl Drop for Runtime {
    fn drop(&mut self) {
        // SAFETY: COM objects/capture sources have been released before Runtime.
        unsafe {
            let _ = MFShutdown();
            CoUninitialize();
        }
    }
}

pub(crate) fn on_mta<T: Send + 'static>(
    work: impl FnOnce() -> Result<T, CaptureError> + Send + 'static,
) -> Result<T, CaptureError> {
    std::thread::Builder::new()
        .name("camera-enumeration".into())
        .spawn(move || {
            let _runtime = Runtime::new()?;
            work()
        })
        .map_err(|_| CaptureError::Platform("enumeration thread creation failed".into()))?
        .join()
        .map_err(|_| CaptureError::Platform("enumeration thread failed".into()))?
}

fn attributes() -> windows_core::Result<IMFAttributes> {
    let mut attrs = None;
    // SAFETY: output pointer is valid for the duration of the call.
    unsafe {
        MFCreateAttributes(&mut attrs, 4)?;
    }
    attrs.ok_or_else(invalid)
}

struct Activations {
    ptr: *mut Option<IMFActivate>,
    count: u32,
}

impl Activations {
    fn enumerate() -> windows_core::Result<Self> {
        let attrs = attributes()?;
        let mut devices = Self {
            ptr: std::ptr::null_mut(),
            count: 0,
        };
        // SAFETY: attributes and output storage remain alive; allocation is freed by Drop.
        unsafe {
            attrs.SetGUID(
                &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID,
            )?;
            MFEnumDeviceSources(&attrs, &mut devices.ptr, &mut devices.count)?;
        }
        if devices.count > 0 && devices.ptr.is_null() {
            return Err(invalid());
        }
        Ok(devices)
    }

    fn entries(&self) -> &[Option<IMFActivate>] {
        if self.count == 0 {
            return &[];
        }
        // SAFETY: MFEnumDeviceSources allocated exactly count COM pointer entries.
        unsafe { std::slice::from_raw_parts(self.ptr, self.count as usize) }
    }
}

impl Drop for Activations {
    fn drop(&mut self) {
        if self.ptr.is_null() {
            return;
        }
        // SAFETY: release each returned COM reference before freeing the pointer array.
        unsafe {
            for i in 0..self.count {
                std::ptr::drop_in_place(self.ptr.add(i as usize));
            }
            CoTaskMemFree(Some(self.ptr.cast()));
        }
    }
}

struct AllocatedString(PWSTR);
impl Drop for AllocatedString {
    fn drop(&mut self) {
        // SAFETY: GetAllocatedString uses the COM task allocator.
        unsafe {
            CoTaskMemFree(Some(self.0.0.cast()));
        }
    }
}

fn string(attrs: &IMFAttributes, key: &GUID) -> windows_core::Result<String> {
    let mut value = AllocatedString(PWSTR::null());
    let mut length = 0;
    // SAFETY: valid out pointers; length excludes the terminating NUL.
    unsafe {
        attrs.GetAllocatedString(key, &mut value.0, &mut length)?;
        if value.0.is_null() {
            return Err(invalid());
        }
        Ok(String::from_utf16_lossy(std::slice::from_raw_parts(
            value.0.0,
            length as usize,
        )))
    }
}

pub(crate) fn enumerate() -> Result<Vec<DeviceInfo>, CaptureError> {
    let devices = Activations::enumerate().map_err(|e| platform("device enumeration", e))?;
    devices
        .entries()
        .iter()
        .enumerate()
        .map(|(index, entry)| {
            let entry = entry
                .as_ref()
                .ok_or_else(|| CaptureError::Platform("empty activation".into()))?;
            let name = string(entry, &MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME)
                .map_err(|e| platform("device label", e))?;
            let link = string(
                entry,
                &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
            )
            .map_err(|e| platform("device identity", e))?;
            Ok(DeviceInfo::new(index as u32, name, link))
        })
        .collect()
}

struct Source(IMFMediaSource);
impl Drop for Source {
    fn drop(&mut self) {
        // SAFETY: this source is owned by this MTA worker and is not used after shutdown.
        unsafe {
            let _ = self.0.Shutdown();
        }
    }
}

fn activate(device: &DeviceInfo) -> Result<Source, CaptureError> {
    let devices = Activations::enumerate().map_err(|e| platform("device enumeration", e))?;
    // Re-resolve the symbolic link, never an enumeration index that could be stale.
    for entry in devices.entries().iter().flatten() {
        let link = string(
            entry,
            &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
        )
        .map_err(|e| platform("device identity", e))?;
        if link == device.symbolic_link_local() {
            // SAFETY: the activation is live and the requested interface is a media source.
            return unsafe { entry.ActivateObject::<IMFMediaSource>() }
                .map(Source)
                .map_err(|e| platform("device activation", e));
        }
    }
    Err(CaptureError::NotFound("selected local camera".into()))
}

fn reader(
    source: &Source,
    callback: Option<&IMFSourceReaderCallback>,
) -> windows_core::Result<IMFSourceReader> {
    let attrs = attributes()?;
    // SAFETY: COM parameters are live; only the video stream is selected.
    unsafe {
        attrs.SetUINT32(&MF_READWRITE_DISABLE_CONVERTERS, 1)?;
        attrs.SetUINT32(&MF_SOURCE_READER_DISCONNECT_MEDIASOURCE_ON_SHUTDOWN, 1)?;
        if let Some(callback) = callback {
            attrs.SetUnknown(&MF_SOURCE_READER_ASYNC_CALLBACK, callback)?;
        }
        let reader = MFCreateSourceReaderFromMediaSource(&source.0, &attrs)?;
        reader.SetStreamSelection(ALL_STREAMS, false)?;
        reader.SetStreamSelection(VIDEO_STREAM, true)?;
        Ok(reader)
    }
}

fn media_mode(media: &IMFMediaType) -> Result<CaptureMode, CaptureError> {
    // SDK mfapi.h documents UINT64 HI32/LO32 packing for FRAME_SIZE and FRAME_RATE.
    // SAFETY: getters write to managed return storage on a live media type.
    let (size, rate, subtype) = unsafe {
        (
            media
                .GetUINT64(&MF_MT_FRAME_SIZE)
                .map_err(|e| platform("frame size", e))?,
            media
                .GetUINT64(&MF_MT_FRAME_RATE)
                .map_err(|e| platform("frame rate", e))?,
            media
                .GetGUID(&MF_MT_SUBTYPE)
                .map_err(|e| platform("pixel subtype", e))?,
        )
    };
    pure::parse_mode(size, rate, subtype.to_u128())
}

fn native_types(
    reader: &IMFSourceReader,
) -> Result<Vec<(CaptureMode, IMFMediaType)>, CaptureError> {
    let mut types = Vec::new();
    for index in 0..u32::MAX {
        // SAFETY: Source Reader owns the returned type; enumeration is bounded by NO_MORE_TYPES.
        match unsafe { reader.GetNativeMediaType(VIDEO_STREAM, index) } {
            Ok(media) => match media_mode(&media) {
                Ok(mode) => types.push((mode, media)),
                Err(CaptureError::UnsupportedMode) => {}
                Err(e) => return Err(e),
            },
            Err(e) if e.code() == MF_E_NO_MORE_TYPES => return Ok(types),
            Err(e) => return Err(platform("native media type", e)),
        }
    }
    Err(CaptureError::Platform(
        "media type enumeration overflow".into(),
    ))
}

pub(crate) fn modes(device: &DeviceInfo) -> Result<Vec<CaptureMode>, CaptureError> {
    let source = activate(device)?;
    let reader = reader(&source, None).map_err(|e| platform("source reader", e))?;
    let mut modes = Vec::new();
    for (mode, _) in native_types(&reader)? {
        if !modes.contains(&mode) {
            modes.push(mode);
        }
    }
    Ok(modes)
}

fn unsupported_control(error: &windows_core::Error) -> bool {
    matches!(error.code(), E_NOINTERFACE | E_NOTIMPL | MF_E_UNSUPPORTED_SERVICE)
        || error.code().0 as u32 == 0x80070490 // HRESULT_FROM_WIN32(ERROR_NOT_FOUND)
        || error.code().0 as u32 == 0x80070492 // HRESULT_FROM_WIN32(ERROR_SET_NOT_FOUND)
}

fn camera_lock(control: &IAMCameraControl, property: i32) -> Option<bool> {
    let (mut min, mut max, mut step, mut default, mut caps) = (0, 0, 0, 0, 0);
    // SAFETY: valid COM object and output pointers; keep the current value, disable auto.
    unsafe {
        if let Err(e) = control.GetRange(
            property,
            &mut min,
            &mut max,
            &mut step,
            &mut default,
            &mut caps,
        ) {
            return if unsupported_control(&e) {
                None
            } else {
                Some(false)
            };
        }
        if caps & CameraControl_Flags_Manual.0 == 0 {
            return None;
        }
        let (mut value, mut flags) = (0, 0);
        if control.Get(property, &mut value, &mut flags).is_err()
            || control
                .Set(property, value, CameraControl_Flags_Manual.0)
                .is_err()
        {
            return Some(false);
        }
        let mut readback = 0;
        Some(
            control.Get(property, &mut readback, &mut flags).is_ok()
                && flags & CameraControl_Flags_Manual.0 != 0
                && flags & CameraControl_Flags_Auto.0 == 0
                && readback == value,
        )
    }
}

fn white_balance_lock(control: &IAMVideoProcAmp) -> Option<bool> {
    let property = VideoProcAmp_WhiteBalance.0;
    let (mut min, mut max, mut step, mut default, mut caps) = (0, 0, 0, 0, 0);
    // SAFETY: same manual/readback protocol as camera_lock.
    unsafe {
        if let Err(e) = control.GetRange(
            property,
            &mut min,
            &mut max,
            &mut step,
            &mut default,
            &mut caps,
        ) {
            return if unsupported_control(&e) {
                None
            } else {
                Some(false)
            };
        }
        if caps & VideoProcAmp_Flags_Manual.0 == 0 {
            return None;
        }
        let (mut value, mut flags) = (0, 0);
        if control.Get(property, &mut value, &mut flags).is_err()
            || control
                .Set(property, value, VideoProcAmp_Flags_Manual.0)
                .is_err()
        {
            return Some(false);
        }
        let mut readback = 0;
        Some(
            control.Get(property, &mut readback, &mut flags).is_ok()
                && flags & VideoProcAmp_Flags_Manual.0 != 0
                && flags & VideoProcAmp_Flags_Auto.0 == 0
                && readback == value,
        )
    }
}

fn controls(source: &Source) -> ControlLocks {
    let (exposure_locked, focus_locked) = match source.0.cast::<IAMCameraControl>() {
        Ok(control) => (
            camera_lock(&control, CameraControl_Exposure.0),
            camera_lock(&control, CameraControl_Focus.0),
        ),
        Err(e) if unsupported_control(&e) => (None, None),
        Err(_) => (Some(false), Some(false)),
    };
    let white_balance_locked = match source.0.cast::<IAMVideoProcAmp>() {
        Ok(control) => white_balance_lock(&control),
        Err(e) if unsupported_control(&e) => None,
        Err(_) => Some(false),
    };
    ControlLocks {
        exposure_locked,
        focus_locked,
        white_balance_locked,
        stabilization_disabled: None,
    }
}

#[derive(Clone, Copy)]
struct Layout {
    mode: CaptureMode,
    pitch: i32,
}

fn layout(media: &IMFMediaType) -> Result<Layout, CaptureError> {
    let mode = media_mode(media)?;
    // mfapi.h: MF_MT_DEFAULT_STRIDE is UINT32 carrying signed INT32 bytes.
    // SAFETY: live media type; default stride comes from the negotiated type.
    let pitch = match unsafe { media.GetUINT32(&MF_MT_DEFAULT_STRIDE) } {
        Ok(value) => value as i32,
        Err(_) if mode.format == PixelFormat::Mjpeg => 0,
        Err(_) => {
            let subtype = unsafe { media.GetGUID(&MF_MT_SUBTYPE) }
                .map_err(|e| platform("pixel subtype", e))?;
            // SAFETY: helper computes the format's canonical stride.
            unsafe { MFGetStrideForBitmapInfoHeader(subtype.data1, mode.size.width) }
                .map_err(|e| platform("pixel stride", e))?
        }
    };
    Ok(Layout { mode, pitch })
}

/// Only this thread-safe Source Reader interface crosses MF callback threads.
struct SharedReader(IMFSourceReader);
// SAFETY: Source Reader methods support the asynchronous MTA callback usage. All
// read scheduling is serialized by CallbackState; no other COM objects cross threads.
unsafe impl Send for SharedReader {}
unsafe impl Sync for SharedReader {}

impl SharedReader {
    fn request(&self) -> windows_core::Result<()> {
        // SAFETY: asynchronous mode requires all output pointers to be null.
        unsafe { self.0.ReadSample(VIDEO_STREAM, 0, None, None, None, None) }
    }
}

struct CallbackState {
    reader: Weak<SharedReader>, // prevents reader -> callback -> reader ownership cycle
    layout: Layout,
    stopped: bool,
    sequence: u64,
    previous_callback: Option<HostTime>,
}

struct Delivery {
    gate: Mutex<CallbackState>,
    mapping: pure::TimestampMapping,
    key: mocap_core::CameraKey,
    sink: LatestFrame,
    stats: Arc<Mutex<CaptureStats>>,
}

impl Delivery {
    fn lost(&self, state: &mut CallbackState) {
        state.stopped = true;
        self.stats.lock().unwrap_or_else(|e| e.into_inner()).lost = true;
        self.sink.close();
    }
}

#[implement(IMFSourceReaderCallback)]
struct Callback {
    delivery: Arc<Delivery>,
}

impl IMFSourceReaderCallback_Impl for Callback_Impl {
    fn OnReadSample(
        &self,
        status: HRESULT,
        _stream: u32,
        flags: u32,
        _relative_pts_100ns: i64,
        sample: Ref<IMFSample>,
    ) -> windows_core::Result<()> {
        let arrival = HostClock::now();
        let delivery = &self.delivery;
        let mut state = delivery.gate.lock().unwrap_or_else(|e| e.into_inner());
        if state.stopped || delivery.sink.is_closed() {
            state.stopped = true;
            return Ok(());
        }
        let fatal = MF_SOURCE_READERF_ERROR.0 | MF_SOURCE_READERF_ENDOFSTREAM.0;
        if status.is_err() || flags & fatal as u32 != 0 {
            delivery.lost(&mut state);
            return Ok(());
        }
        let changed = MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED.0
            | MF_SOURCE_READERF_NATIVEMEDIATYPECHANGED.0;
        if flags & changed as u32 != 0 {
            // A type notification can occur even when geometry stays unchanged.
            // Read back before copying; changed geometry requires recalibration.
            let current = state
                .reader
                .upgrade()
                .and_then(|reader| {
                    // SAFETY: reader is live, and this callback serializes its reads.
                    unsafe { reader.0.GetCurrentMediaType(VIDEO_STREAM) }.ok()
                })
                .and_then(|media| layout(&media).ok());
            if !current.is_some_and(|current| {
                current.mode == state.layout.mode && current.pitch == state.layout.pitch
            }) {
                delivery.lost(&mut state);
                return Ok(());
            }
        }
        if let Some(sample) = sample.as_ref() {
            let layout = state.layout;
            match copy_sample(sample, layout) {
                Ok(data) => {
                    // mfidl.h declares DeviceTimestamp; mfapi.h MetadataTimeStamps
                    // distinguishes Device (QPC, 100 ns) from Presentation (PTS).
                    // The ordinary Source Reader timestamp is relative to streaming
                    // start, not absolute QPC. DeviceTimestamp has the QPC epoch:
                    // https://learn.microsoft.com/en-us/windows/win32/medfound/mfsampleextension-devicetimestamp
                    // Device availability/correctness remains hardware-unverified.
                    // SAFETY: sample is borrowed for the callback duration.
                    let driver =
                        unsafe { sample.GetUINT64(&MFSampleExtension_DeviceTimestamp) }.ok();
                    let (timestamp, timestamp_kind) = delivery.mapping.timestamp(driver, arrival);
                    let delivered_at = HostClock::now();
                    delivery.sink.publish(Frame {
                        camera: delivery.key,
                        sequence: state.sequence,
                        timestamp,
                        timestamp_kind,
                        delivered_at,
                        size: layout.mode.size,
                        format: layout.mode.format,
                        stride: pure::row_bytes(layout.mode).ok_or_else(invalid)?,
                        data: data.into(),
                    });
                    state.sequence = state.sequence.saturating_add(1);
                    let mut stats = delivery.stats.lock().unwrap_or_else(|e| e.into_inner());
                    stats.frames = stats.frames.saturating_add(1);
                    if timestamp_kind == TimestampKind::Driver {
                        stats.driver_timestamp_frames += 1;
                    } else {
                        stats.arrival_timestamp_frames += 1;
                    }
                    if let Some(previous) = state.previous_callback {
                        stats.callback_intervals += 1;
                        stats.callback_interval_ns = stats
                            .callback_interval_ns
                            .saturating_add(arrival.0.saturating_sub(previous.0) as u64);
                    }
                    state.previous_callback = Some(arrival);
                }
                Err(_) => {
                    delivery.lost(&mut state);
                    return Ok(());
                }
            }
        }
        // Stream ticks/null samples are valid; request another sample without inference.
        match state.reader.upgrade() {
            Some(reader) if reader.request().is_ok() => {}
            _ => delivery.lost(&mut state),
        }
        Ok(())
    }

    fn OnFlush(&self, _stream: u32) -> windows_core::Result<()> {
        Ok(())
    }

    fn OnEvent(&self, _stream: u32, event: Ref<IMFMediaEvent>) -> windows_core::Result<()> {
        let mut state = self.delivery.gate.lock().unwrap_or_else(|e| e.into_inner());
        if state.stopped {
            return Ok(());
        }
        if let Some(event) = event.as_ref() {
            // SAFETY: event interface is valid during this callback.
            let failed = unsafe { event.GetStatus() }.map_or(true, |status| status.is_err());
            if failed {
                self.delivery.lost(&mut state);
            }
        }
        Ok(())
    }
}

struct Locked2D(IMF2DBuffer);
impl Drop for Locked2D {
    fn drop(&mut self) {
        // SAFETY: constructed only after a successful 2D lock.
        unsafe {
            let _ = self.0.Unlock2D();
        }
    }
}

struct LockedBuffer(IMFMediaBuffer);
impl Drop for LockedBuffer {
    fn drop(&mut self) {
        // SAFETY: constructed only after a successful linear lock.
        unsafe {
            let _ = self.0.Unlock();
        }
    }
}

fn copy_sample(sample: &IMFSample, layout: Layout) -> windows_core::Result<Vec<u8>> {
    // SAFETY: live sample; preserve single-buffer 2D interfaces where possible.
    let buffer = unsafe {
        if sample.GetBufferCount()? == 1 {
            sample.GetBufferByIndex(0)?
        } else {
            sample.ConvertToContiguousBuffer()?
        }
    };
    if layout.mode.format != PixelFormat::Mjpeg {
        if let Ok(two) = buffer.cast::<IMF2DBuffer2>() {
            let (mut scan, mut start, mut pitch, mut len) =
                (std::ptr::null_mut(), std::ptr::null_mut(), 0, 0);
            // SAFETY: lock reports the complete allocation so every row is bounds-checked.
            unsafe {
                two.Lock2DSize(
                    MF2DBuffer_LockFlags_Read,
                    &mut scan,
                    &mut pitch,
                    &mut start,
                    &mut len,
                )?;
            }
            let _locked = Locked2D(two.cast()?);
            if scan.is_null() || start.is_null() || len == 0 || len as usize > isize::MAX as usize {
                return Err(invalid());
            }
            let offset = (scan as usize)
                .checked_sub(start as usize)
                .ok_or_else(invalid)?;
            // SAFETY: the allocation is pinned until _locked is dropped.
            let input = unsafe { std::slice::from_raw_parts(start, len as usize) };
            return pure::pack_rows(input, offset, pitch, layout.mode).ok_or_else(invalid);
        }
        if let Ok(two) = buffer.cast::<IMF2DBuffer>() {
            return copy_legacy_2d(two, layout.mode);
        }
    }
    let (mut start, mut current, mut max) = (std::ptr::null_mut(), 0, 0);
    // SAFETY: linear lock returns address, allocation size and initialized byte length.
    unsafe {
        buffer.Lock(&mut start, Some(&mut max), Some(&mut current))?;
    }
    let _locked = LockedBuffer(buffer);
    if start.is_null() || current == 0 || current > max || current as usize > isize::MAX as usize {
        return Err(invalid());
    }
    // SAFETY: read only initialized bytes while the buffer is locked.
    let input = unsafe { std::slice::from_raw_parts(start, current as usize) };
    let offset = if layout.pitch < 0 {
        (layout.mode.size.height as usize - 1)
            .checked_mul(layout.pitch.unsigned_abs() as usize)
            .ok_or_else(invalid)?
    } else {
        0
    };
    pure::pack_rows(input, offset, layout.pitch, layout.mode).ok_or_else(invalid)
}

fn copy_legacy_2d(two: IMF2DBuffer, mode: CaptureMode) -> windows_core::Result<Vec<u8>> {
    let (mut scan, mut pitch) = (std::ptr::null_mut(), 0);
    // SAFETY: IMF2DBuffer guarantees access to the negotiated image via Lock2D;
    // allocation/current lengths from IMFMediaBuffer are not valid 2D bounds.
    // https://learn.microsoft.com/en-us/windows/win32/api/mfobjects/nn-mfobjects-imf2dbuffer
    unsafe {
        two.Lock2D(&mut scan, &mut pitch)?;
    }
    let _locked = Locked2D(two);
    let row = pure::row_bytes(mode).ok_or_else(invalid)?;
    if scan.is_null()
        || row == 0
        || pitch.unsigned_abs() < row
        || (mode.format == PixelFormat::Nv12 && pitch <= 0)
    {
        return Err(invalid());
    }
    let rows = if mode.format == PixelFormat::Nv12 {
        mode.size
            .height
            .checked_add(mode.size.height / 2)
            .ok_or_else(invalid)?
    } else {
        mode.size.height
    };
    let bytes = (row as usize)
        .checked_mul(rows as usize)
        .ok_or_else(invalid)?;
    let mut data = Vec::new();
    data.try_reserve_exact(bytes).map_err(|_| invalid())?;
    for y in 0..rows {
        let offset = isize::try_from(i64::from(y) * i64::from(pitch)).map_err(|_| invalid())?;
        // SAFETY: scan is row zero of a locked MF image of the confirmed media
        // type. Each row has at least row bytes. NV12's UV plane follows its Y
        // plane at the same positive pitch. Read only pixel bytes, never padding.
        let pixels = unsafe { std::slice::from_raw_parts(scan.offset(offset), row as usize) };
        data.extend_from_slice(pixels);
    }
    Ok(data)
}

pub(crate) struct Session {
    descriptor: CameraDescriptor,
    delivery: Arc<Delivery>,
    reader: Arc<SharedReader>,
    _source: Source,
    _runtime: Runtime, // last: release reader and source before MFShutdown
}

impl Session {
    pub(crate) fn start(
        device: &DeviceInfo,
        requested: CaptureMode,
        sink: LatestFrame,
        stats: Arc<Mutex<CaptureStats>>,
    ) -> Result<Self, CaptureError> {
        let runtime = Runtime::new()?;
        let source = activate(device)?;
        let locks = controls(&source);
        let mapping = clock_mapping()?;
        let initial_layout = Layout {
            mode: requested,
            pitch: 0,
        };
        let delivery = Arc::new(Delivery {
            gate: Mutex::new(CallbackState {
                reader: Weak::new(),
                layout: initial_layout,
                stopped: false,
                sequence: 0,
                previous_callback: None,
            }),
            mapping,
            key: device.camera_key(),
            sink,
            stats,
        });
        let callback: IMFSourceReaderCallback = Callback {
            delivery: delivery.clone(),
        }
        .into();
        let reader =
            reader(&source, Some(&callback)).map_err(|e| platform("async source reader", e))?;
        let selected = native_types(&reader)?
            .into_iter()
            .find(|(mode, _)| *mode == requested)
            .map(|(_, media)| media)
            .ok_or(CaptureError::UnsupportedMode)?;
        // SAFETY: source reader has not begun reading and media type is native video.
        unsafe { reader.SetCurrentMediaType(VIDEO_STREAM, None, &selected) }
            .map_err(|e| platform("mode negotiation", e))?;
        let actual = unsafe { reader.GetCurrentMediaType(VIDEO_STREAM) }
            .map_err(|e| platform("mode readback", e))?;
        let actual_layout = layout(&actual)?;
        // Store the confirmed layout before scheduling the first asynchronous read.
        delivery
            .gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .layout = actual_layout;
        Self::finish(device, locks, delivery, reader, source, runtime)
    }

    fn finish(
        device: &DeviceInfo,
        controls: ControlLocks,
        delivery: Arc<Delivery>,
        reader: IMFSourceReader,
        source: Source,
        runtime: Runtime,
    ) -> Result<Self, CaptureError> {
        let mode = delivery
            .gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .layout
            .mode;
        let descriptor = CameraDescriptor {
            key: device.camera_key(),
            name: device.friendly_name.clone(),
            active_mode: Some(mode),
            controls,
        };
        let reader = Arc::new(SharedReader(reader));
        delivery
            .gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .reader = Arc::downgrade(&reader);
        let session = Self {
            descriptor,
            delivery,
            reader,
            _source: source,
            _runtime: runtime,
        };
        if session
            .delivery
            .gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .stopped
        {
            return Err(CaptureError::DeviceLost);
        }
        session
            .reader
            .request()
            .map_err(|e| platform("initial read", e))?;
        Ok(session)
    }

    pub(crate) fn descriptor(&self) -> CameraDescriptor {
        self.descriptor.clone()
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        {
            let mut state = self.delivery.gate.lock().unwrap_or_else(|e| e.into_inner());
            state.stopped = true;
            state.reader = Weak::new();
            self.delivery.sink.close();
        }
        // SAFETY: no callback can publish or request another read after the gate.
        // Shutdown runs here on the capture worker, never on an MF work queue.
        unsafe {
            let _ = self.reader.0.Flush(ALL_STREAMS);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{CameraKey, DeviceId, ImageSize};

    fn delivery() -> Arc<Delivery> {
        Arc::new(Delivery {
            gate: Mutex::new(CallbackState {
                reader: Weak::new(),
                layout: Layout {
                    mode: CaptureMode {
                        size: ImageSize {
                            width: 2,
                            height: 2,
                        },
                        format: PixelFormat::Yuy2,
                        fps_num: 30,
                        fps_den: 1,
                    },
                    pitch: 4,
                },
                stopped: false,
                sequence: 0,
                previous_callback: None,
            }),
            mapping: pure::TimestampMapping::measured(0, HostTime(0), HostTime(0)),
            key: CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            },
            sink: LatestFrame::new(),
            stats: Arc::default(),
        })
    }

    #[test]
    fn callback_errors_end_of_stream_and_missing_reader_mark_lost() {
        for (status, flags) in [
            (E_FAIL, 0),
            (HRESULT(0), MF_SOURCE_READERF_ENDOFSTREAM.0 as u32),
            (HRESULT(0), MF_SOURCE_READERF_STREAMTICK.0 as u32),
        ] {
            let delivery = delivery();
            let callback: IMFSourceReaderCallback = Callback {
                delivery: delivery.clone(),
            }
            .into();
            // SAFETY: invoking our own callback with no sample; no camera is involved.
            unsafe { callback.OnReadSample(status, 0, flags, 0, None) }.expect("callback result");
            assert!(delivery.stats.lock().expect("stats").lost);
            assert!(delivery.sink.is_closed());
            assert!(delivery.sink.take().is_none());
        }
    }

    #[test]
    fn closed_slot_suppresses_later_callbacks_without_marking_lost() {
        let delivery = delivery();
        delivery.sink.close();
        let callback: IMFSourceReaderCallback = Callback {
            delivery: delivery.clone(),
        }
        .into();
        // SAFETY: invoking our own callback; closure must short-circuit sample access.
        unsafe { callback.OnReadSample(E_FAIL, 0, 0, 0, None) }.expect("callback result");
        assert!(!delivery.stats.lock().expect("stats").lost);
        assert!(delivery.gate.lock().expect("state").stopped);
    }

    #[test]
    fn linear_mf_buffer_is_copied_with_negotiated_stride() {
        on_mta(|| {
            // SAFETY: MF is initialized; these are synthetic memory buffers only.
            let (sample, buffer) = unsafe { (MFCreateSample(), MFCreateMemoryBuffer(12)) };
            let sample = sample.map_err(|e| platform("test sample", e))?;
            let buffer = buffer.map_err(|e| platform("test buffer", e))?;
            let mut pointer = std::ptr::null_mut();
            unsafe { buffer.Lock(&mut pointer, None, None) }
                .map_err(|e| platform("test lock", e))?;
            {
                let _locked = LockedBuffer(buffer.clone());
                // SAFETY: the synthetic allocation has exactly twelve writable bytes.
                unsafe {
                    std::ptr::copy_nonoverlapping(
                        [1, 2, 3, 4, 0, 0, 5, 6, 7, 8, 0, 0].as_ptr(),
                        pointer,
                        12,
                    );
                }
            }
            unsafe {
                buffer
                    .SetCurrentLength(12)
                    .and_then(|()| sample.AddBuffer(&buffer))
            }
            .map_err(|e| platform("test sample buffer", e))?;
            let layout = Layout {
                mode: CaptureMode {
                    size: ImageSize {
                        width: 2,
                        height: 2,
                    },
                    format: PixelFormat::Yuy2,
                    fps_num: 30,
                    fps_den: 1,
                },
                pitch: 6,
            };
            assert_eq!(
                copy_sample(&sample, layout).map_err(|e| platform("test copy", e))?,
                [1, 2, 3, 4, 5, 6, 7, 8]
            );
            Ok(())
        })
        .expect("synthetic MF buffer test");
    }

    #[test]
    fn mf_2d_buffers_preserve_top_down_pixel_order_with_either_pitch_sign() {
        on_mta(|| {
            for bottom_up in [false, true] {
                // SAFETY: synthetic CPU-backed 2D buffer, no camera or GPU device.
                let buffer =
                    unsafe { MFCreate2DMediaBuffer(2, 2, MFVideoFormat_RGB32.data1, bottom_up) }
                        .map_err(|e| platform("test 2D buffer", e))?;
                let two = buffer
                    .cast::<IMF2DBuffer>()
                    .map_err(|e| platform("test 2D interface", e))?;
                let (mut scan, mut pitch) = (std::ptr::null_mut(), 0);
                unsafe { two.Lock2D(&mut scan, &mut pitch) }
                    .map_err(|e| platform("test 2D lock", e))?;
                {
                    let _locked = Locked2D(two.clone());
                    assert!(!scan.is_null());
                    assert!(pitch.unsigned_abs() >= 8);
                    // SAFETY: two rows of eight bytes in a locked 2x2 RGB32 image.
                    unsafe {
                        std::ptr::copy_nonoverlapping([1, 2, 3, 4, 5, 6, 7, 8].as_ptr(), scan, 8);
                        std::ptr::copy_nonoverlapping(
                            [9, 10, 11, 12, 13, 14, 15, 16].as_ptr(),
                            scan.offset(pitch as isize),
                            8,
                        );
                    }
                }
                let sample = unsafe { MFCreateSample() }.map_err(|e| platform("test sample", e))?;
                unsafe { sample.AddBuffer(&buffer) }
                    .map_err(|e| platform("test sample buffer", e))?;
                let layout = Layout {
                    mode: CaptureMode {
                        size: ImageSize {
                            width: 2,
                            height: 2,
                        },
                        format: PixelFormat::Bgra8,
                        fps_num: 30,
                        fps_den: 1,
                    },
                    pitch,
                };
                let expected = (1..=16).collect::<Vec<u8>>();
                assert_eq!(
                    copy_legacy_2d(two, layout.mode).map_err(|e| platform("legacy 2D copy", e))?,
                    expected
                );
                assert_eq!(
                    copy_sample(&sample, layout).map_err(|e| platform("2D copy", e))?,
                    expected
                );
            }
            Ok(())
        })
        .expect("synthetic MF 2D buffer test");
    }
}
