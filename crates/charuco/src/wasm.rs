//! Single-instance synchronous ABI; allocation ownership stays inside Rust.
use std::cell::RefCell;

use crate::{BoardSpec, DetectorConfig, Dictionary, Error, RgbaGray, detect};

const MAX_BYTES: usize = 64 * 1024 * 1024;
type Allocation = (usize, Box<[u8]>);
thread_local! {
    static BUFFERS: RefCell<Vec<Allocation>> = const { RefCell::new(Vec::new()) };
    static RESULT: RefCell<Vec<f32>> = const { RefCell::new(Vec::new()) };
}

#[unsafe(no_mangle)]
pub extern "C" fn charuco_alloc(len: usize) -> *mut u8 {
    if len == 0 || len > MAX_BYTES {
        return std::ptr::null_mut();
    }
    BUFFERS.with_borrow_mut(|buffers| {
        if buffers.len() >= 4
            || buffers.iter().map(|(_, b)| b.len()).sum::<usize>() > MAX_BYTES - len
        {
            return std::ptr::null_mut();
        }
        let mut buffer = vec![0; len].into_boxed_slice();
        let ptr = buffer.as_mut_ptr();
        buffers.push((ptr as usize, buffer));
        ptr
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn charuco_free(ptr: *mut u8, len: usize) {
    BUFFERS.with_borrow_mut(|buffers| {
        if let Some(index) = buffers
            .iter()
            .position(|(p, b)| *p == ptr as usize && b.len() == len)
        {
            buffers.swap_remove(index);
        }
    });
}

#[unsafe(no_mangle)]
pub extern "C" fn charuco_detect_rgba(
    ptr: *const u8,
    width: u32,
    height: u32,
    squares_x: u32,
    squares_y: u32,
    square_len: f32,
    marker_len: f32,
) -> i32 {
    RESULT.with_borrow_mut(Vec::clear);
    let board = BoardSpec {
        squares_x,
        squares_y,
        square_len,
        marker_len,
        dictionary: Dictionary::Aruco4x4_50,
    };
    if board.validate().is_err() {
        return -2;
    }
    let Some(stride) = (width as usize).checked_mul(4) else {
        return -1;
    };
    let Some(bytes) = stride.checked_mul(height as usize) else {
        return -1;
    };
    BUFFERS.with_borrow(|buffers| {
        let Some((_, buffer)) = buffers
            .iter()
            .find(|(p, b)| *p == ptr as usize && b.len() >= bytes)
        else {
            return -1;
        };
        let gray = match RgbaGray::new(width as usize, height as usize, stride, buffer) {
            Ok(gray) => gray,
            Err(_) => return -1,
        };
        match detect(gray.view(), &board, &DetectorConfig::default()) {
            Ok(found) if found.stats.work_limit_reached => -4,
            Ok(found) => {
                let count = found.corners.len() as i32;
                RESULT.with_borrow_mut(|result| {
                    result.reserve(found.corners.len() * 3);
                    for c in found.corners {
                        result.extend_from_slice(&[c.id as f32, c.u, c.v]);
                    }
                });
                count
            }
            Err(Error::InvalidImage) => -1,
            Err(Error::InvalidBoard) => -2,
            Err(Error::InvalidConfig) => -3,
        }
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn charuco_result_ptr() -> *const f32 {
    RESULT.with_borrow(|result| {
        if result.is_empty() {
            std::ptr::null()
        } else {
            result.as_ptr()
        }
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn charuco_version() -> u32 {
    1
}
