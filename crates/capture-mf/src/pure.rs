//! Platform-independent validation, layout, and clock arithmetic.

use mocap_capture::{CaptureError, CaptureMode, PixelFormat};
use mocap_core::{HostTime, ImageSize, TimestampKind};

const VIDEO_GUID_TAIL: u128 = 0x0000_0010_8000_00aa_0038_9b71;

pub(crate) fn subtype_format(guid: u128) -> Option<PixelFormat> {
    if guid & ((1_u128 << 96) - 1) != VIDEO_GUID_TAIL {
        return None;
    }
    match (guid >> 96) as u32 {
        0x3231564e => Some(PixelFormat::Nv12),
        0x32595559 => Some(PixelFormat::Yuy2),
        0x47504a4d => Some(PixelFormat::Mjpeg),
        22 | 21 => Some(PixelFormat::Bgra8), // RGB32 / ARGB32; RGB32 alpha is unspecified.
        _ => None,
    }
}

pub(crate) fn parse_mode(size: u64, rate: u64, subtype: u128) -> Result<CaptureMode, CaptureError> {
    let mode = CaptureMode {
        size: ImageSize {
            width: (size >> 32) as u32,
            height: size as u32,
        },
        format: subtype_format(subtype).ok_or(CaptureError::UnsupportedMode)?,
        fps_num: (rate >> 32) as u32,
        fps_den: rate as u32,
    };
    validate_mode(mode)?;
    Ok(mode)
}

pub(crate) fn validate_mode(mode: CaptureMode) -> Result<(), CaptureError> {
    if mode.size.width == 0
        || mode.size.height == 0
        || mode.fps_num == 0
        || mode.fps_den == 0
        || (mode.format == PixelFormat::Nv12
            && (!mode.size.width.is_multiple_of(2) || !mode.size.height.is_multiple_of(2)))
        || (mode.format == PixelFormat::Yuy2 && !mode.size.width.is_multiple_of(2))
    {
        return Err(CaptureError::UnsupportedMode);
    }
    Ok(())
}

pub(crate) fn row_bytes(mode: CaptureMode) -> Option<u32> {
    mode.size.width.checked_mul(match mode.format {
        PixelFormat::Nv12 => 1,
        PixelFormat::Yuy2 => 2,
        PixelFormat::Bgra8 => 4,
        PixelFormat::Rgb8 => 3,
        PixelFormat::Mjpeg => return Some(0),
    })
}

/// Copy rows without conversion, removing padding and preserving top-down order.
pub(crate) fn pack_rows(
    input: &[u8],
    scan_offset: usize,
    pitch: i32,
    mode: CaptureMode,
) -> Option<Vec<u8>> {
    if mode.format == PixelFormat::Mjpeg {
        return Some(input.to_vec());
    }
    let row = row_bytes(mode)? as usize;
    if row == 0 || pitch.unsigned_abs() < row as u32 {
        return None;
    }
    if mode.format == PixelFormat::Nv12 && pitch <= 0 {
        return None;
    }
    let rows = if mode.format == PixelFormat::Nv12 {
        mode.size.height.checked_add(mode.size.height / 2)?
    } else {
        mode.size.height
    };
    let len = row.checked_mul(rows as usize)?;
    let mut data = Vec::new();
    data.try_reserve_exact(len).ok()?;
    for y in 0..rows {
        let start = i128::try_from(scan_offset).ok()? + i128::from(y) * i128::from(pitch);
        let start = usize::try_from(start).ok()?;
        data.extend_from_slice(input.get(start..start.checked_add(row)?)?);
    }
    Some(data)
}

pub(crate) fn qpc_100ns(counter: i64, frequency: i64) -> Option<i64> {
    if counter < 0 || frequency <= 0 {
        return None;
    }
    i64::try_from(i128::from(counter) * 10_000_000 / i128::from(frequency)).ok()
}

/// Offset measured against QPC expressed in 100 ns at capture startup.
#[derive(Clone, Copy)]
pub(crate) struct TimestampMapping {
    offset_ns: i128,
}

impl TimestampMapping {
    pub(crate) fn measured(system_100ns: i64, before: HostTime, after: HostTime) -> Self {
        let midpoint = (i128::from(before.0) + i128::from(after.0)) / 2;
        Self {
            offset_ns: midpoint - i128::from(system_100ns) * 100,
        }
    }

    /// Only a device-driver QPC timestamp is accepted. Source Reader PTS is relative
    /// to streaming start and MUST NOT be treated as absolute QPC time.
    pub(crate) fn timestamp(
        self,
        driver_100ns: Option<u64>,
        arrival: HostTime,
    ) -> (HostTime, TimestampKind) {
        let mapped = driver_100ns
            .and_then(|t| i64::try_from(i128::from(t) * 100 + self.offset_ns).ok())
            .map(HostTime);
        // Reject timestamps ahead of receipt or over five seconds old. This is a
        // sanity check, not evidence of sensor accuracy or driver correctness.
        match mapped {
            Some(time)
                if (0..=5_000_000_000_i128)
                    .contains(&(i128::from(arrival.0) - i128::from(time.0))) =>
            {
                (time, TimestampKind::Driver)
            }
            _ => (arrival, TimestampKind::Arrival),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn guid(code: u32) -> u128 {
        (u128::from(code) << 96) | VIDEO_GUID_TAIL
    }
    fn mode(format: PixelFormat) -> CaptureMode {
        CaptureMode {
            size: ImageSize {
                width: 2,
                height: 2,
            },
            format,
            fps_num: 30,
            fps_den: 1,
        }
    }

    #[test]
    fn subtypes_require_the_entire_guid() {
        for (code, format) in [
            (0x3231564e, PixelFormat::Nv12),
            (0x32595559, PixelFormat::Yuy2),
            (0x47504a4d, PixelFormat::Mjpeg),
            (22, PixelFormat::Bgra8),
            (21, PixelFormat::Bgra8),
        ] {
            assert_eq!(subtype_format(guid(code)), Some(format));
            assert_eq!(subtype_format(guid(code) ^ 1), None);
        }
        assert_eq!(subtype_format(guid(0)), None);
    }

    #[test]
    fn packed_mode_attributes_and_invalid_rates() {
        let parsed = parse_mode(
            (1920_u64 << 32) | 1080,
            (60000_u64 << 32) | 1001,
            guid(0x3231564e),
        )
        .unwrap();
        assert_eq!(
            parsed.size,
            ImageSize {
                width: 1920,
                height: 1080
            }
        );
        assert_eq!((parsed.fps_num, parsed.fps_den), (60000, 1001));
        for (size, rate) in [
            (0, 30_u64 << 32 | 1),
            (2_u64 << 32 | 2, 30_u64 << 32),
            (2_u64 << 32 | 2, 1),
            (3_u64 << 32 | 2, 30_u64 << 32 | 1),
        ] {
            assert!(parse_mode(size, rate, guid(0x3231564e)).is_err());
        }
    }

    #[test]
    fn timestamp_midpoint_units_fallback_and_overflow() {
        let map = TimestampMapping::measured(100_000, HostTime(900), HostTime(1100));
        assert_eq!(
            map.timestamp(Some(100_010), HostTime(3000)),
            (HostTime(2000), TimestampKind::Driver)
        );
        assert_eq!(
            map.timestamp(None, HostTime(3000)),
            (HostTime(3000), TimestampKind::Arrival)
        );
        assert_eq!(
            map.timestamp(Some(u64::MAX), HostTime(3000)),
            (HostTime(3000), TimestampKind::Arrival)
        );
        assert_eq!(
            map.timestamp(Some(100_010), HostTime(1500)).1,
            TimestampKind::Arrival
        );
        assert_eq!(
            map.timestamp(Some(100_010), HostTime(6_000_000_000)).1,
            TimestampKind::Arrival
        );
        let negative = TimestampMapping::measured(10, HostTime(-1100), HostTime(-900));
        assert_eq!(negative.timestamp(Some(11), HostTime(0)).0, HostTime(-900));
    }

    #[test]
    fn qpc_frequency_conversion_is_checked() {
        assert_eq!(qpc_100ns(12_345, 1_000), Some(123_450_000));
        assert_eq!(qpc_100ns(1, 3), Some(3_333_333));
        assert_eq!(qpc_100ns(0, 10_000_000), Some(0));
        assert_eq!(qpc_100ns(1, 0), None);
        assert_eq!(qpc_100ns(-1, 1000), None);
        assert_eq!(qpc_100ns(i64::MAX, 1), None);
    }

    #[test]
    fn rows_remove_padding_flip_negative_pitch_and_keep_nv12_planes() {
        assert_eq!(
            pack_rows(
                &[1, 2, 3, 4, 0, 0, 5, 6, 7, 8],
                0,
                6,
                mode(PixelFormat::Yuy2)
            ),
            Some(vec![1, 2, 3, 4, 5, 6, 7, 8])
        );
        assert_eq!(
            pack_rows(&[1, 2, 3, 4, 5, 6, 7, 8], 4, -4, mode(PixelFormat::Yuy2)),
            Some(vec![5, 6, 7, 8, 1, 2, 3, 4])
        );
        assert_eq!(
            pack_rows(
                &[1, 2, 0, 0, 3, 4, 0, 0, 5, 6],
                0,
                4,
                mode(PixelFormat::Nv12)
            ),
            Some(vec![1, 2, 3, 4, 5, 6])
        );
        assert!(pack_rows(&[0; 7], 4, -4, mode(PixelFormat::Yuy2)).is_none());
        assert!(pack_rows(&[0; 8], 0, -4, mode(PixelFormat::Yuy2)).is_none());
        assert!(pack_rows(&[0; 8], 0, 2, mode(PixelFormat::Yuy2)).is_none());
        assert!(pack_rows(&[0; 8], 2, -2, mode(PixelFormat::Nv12)).is_none());
    }
}
