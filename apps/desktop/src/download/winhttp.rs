//! WinHTTP FFI stays on the setup thread, with redirects and ambient credentials disabled.
use super::{Failure, Fetcher, Response, Result, https_parts};
use std::{ffi::c_void, io::Read};
use windows::{
    Win32::Networking::WinHttp::*,
    core::{PCWSTR, w},
};

struct Handle(*mut c_void);
impl Handle {
    fn new(raw: *mut c_void) -> Result<Self> {
        if raw.is_null() {
            Err(Failure::HttpError)
        } else {
            Ok(Self(raw))
        }
    }
}
impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: each non-null WinHTTP handle is uniquely owned and closed once.
        unsafe {
            let _ = WinHttpCloseHandle(self.0);
        }
    }
}
struct Body {
    request: Handle,
    _connection: Handle,
    _session: Handle,
}
impl Read for Body {
    fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
        let mut received = 0;
        let count = bytes.len().min(u32::MAX as usize) as u32;
        // SAFETY: buffer is writable for count bytes; request remains owned.
        unsafe {
            WinHttpReadData(
                self.request.0,
                bytes.as_mut_ptr().cast(),
                count,
                &mut received,
            )
        }
        .map_err(|_| std::io::Error::other("setup read failed"))?;
        Ok(received as usize)
    }
}
fn header(request: &Handle, kind: u32) -> Option<String> {
    let mut buffer = [0_u16; 4096];
    let mut length = (buffer.len() * 2) as u32;
    // SAFETY: bounded UTF-16 buffer, no named header or index requested.
    unsafe {
        WinHttpQueryHeaders(
            request.0,
            kind,
            PCWSTR::null(),
            Some(buffer.as_mut_ptr().cast()),
            &mut length,
            std::ptr::null_mut(),
        )
    }
    .ok()?;
    let units = buffer.iter().position(|&c| c == 0)?;
    String::from_utf16(&buffer[..units]).ok()
}
pub(super) struct WinHttp;
impl Fetcher for WinHttp {
    fn open(&self, url: &str, offset: u64) -> Result<Response> {
        let (host, path) = https_parts(url)?;
        let host: Vec<u16> = host.encode_utf16().chain([0]).collect();
        let path: Vec<u16> = path.encode_utf16().chain([0]).collect();
        // SAFETY: all pointers live through synchronous calls; handles use RAII.
        unsafe {
            let session = Handle::new(WinHttpOpen(
                w!("tc-mocap/setup"),
                WINHTTP_ACCESS_TYPE_NO_PROXY,
                PCWSTR::null(),
                PCWSTR::null(),
                0,
            ))?;
            WinHttpSetTimeouts(session.0, 10000, 15000, 15000, 30000)
                .map_err(|_| Failure::HttpError)?;
            let connection = Handle::new(WinHttpConnect(session.0, PCWSTR(host.as_ptr()), 443, 0))?;
            let request = Handle::new(WinHttpOpenRequest(
                connection.0,
                w!("GET"),
                PCWSTR(path.as_ptr()),
                PCWSTR::null(),
                PCWSTR::null(),
                std::ptr::null(),
                WINHTTP_FLAG_SECURE,
            ))?;
            let disable = WINHTTP_DISABLE_REDIRECTS
                | WINHTTP_DISABLE_COOKIES
                | WINHTTP_DISABLE_AUTHENTICATION;
            WinHttpSetOption(
                Some(request.0.cast_const()),
                WINHTTP_OPTION_DISABLE_FEATURE,
                Some(&disable.to_ne_bytes()),
            )
            .map_err(|_| Failure::HttpError)?;
            WinHttpSetOption(
                Some(request.0.cast_const()),
                WINHTTP_OPTION_AUTOLOGON_POLICY,
                Some(&WINHTTP_AUTOLOGON_SECURITY_LEVEL_HIGH.to_ne_bytes()),
            )
            .map_err(|_| Failure::HttpError)?;
            let headers: Vec<u16> = if offset > 0 {
                format!("Accept-Encoding: identity\r\nRange: bytes={offset}-\r\n")
            } else {
                "Accept-Encoding: identity\r\n".into()
            }
            .encode_utf16()
            .collect();
            WinHttpSendRequest(request.0, Some(&headers), None, 0, 0, 0)
                .map_err(|_| Failure::HttpError)?;
            WinHttpReceiveResponse(request.0, std::ptr::null_mut())
                .map_err(|_| Failure::HttpError)?;
            let mut status = 0_u32;
            let mut length = 4;
            WinHttpQueryHeaders(
                request.0,
                WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                PCWSTR::null(),
                Some((&mut status as *mut u32).cast()),
                &mut length,
                std::ptr::null_mut(),
            )
            .map_err(|_| Failure::HttpError)?;
            let content_length = header(&request, WINHTTP_QUERY_CONTENT_LENGTH)
                .map(|s| s.parse::<u64>().map_err(|_| Failure::HttpError))
                .transpose()?;
            Ok(Response {
                status,
                location: header(&request, WINHTTP_QUERY_LOCATION),
                length: content_length,
                range: header(&request, WINHTTP_QUERY_CONTENT_RANGE),
                body: Box::new(Body {
                    request,
                    _connection: connection,
                    _session: session,
                }),
            })
        }
    }
}
