//! Bilinear affine sampling into a reusable NCHW buffer.

use crate::{
    InferenceError, Roi,
    manifest::{ColorOrder, InputSpec, PadAnchor, ResizeMode},
};
use mocap_capture::{Frame, PixelFormat};

/// Row-major input-to-source affine, in unmirrored image pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Affine2D {
    pub a: f32,
    pub b: f32,
    pub tx: f32,
    pub c: f32,
    pub d: f32,
    pub ty: f32,
}

impl Affine2D {
    /// Transform one pixel coordinate.
    pub fn transform(self, x: f32, y: f32) -> (f32, f32) {
        (
            self.a * x + self.b * y + self.tx,
            self.c * x + self.d * y + self.ty,
        )
    }
    /// Invert a finite nonsingular affine.
    pub fn inverse(self) -> Result<Self, InferenceError> {
        let det = self.a * self.d - self.b * self.c;
        if !self.is_finite() || !det.is_finite() || det.abs() < 1e-12 {
            return Err(error("singular affine"));
        }
        Ok(Self {
            a: self.d / det,
            b: -self.b / det,
            c: -self.c / det,
            d: self.a / det,
            tx: (self.b * self.ty - self.d * self.tx) / det,
            ty: (self.c * self.tx - self.a * self.ty) / det,
        })
    }
    /// Whether all coefficients are finite.
    pub fn is_finite(self) -> bool {
        [self.a, self.b, self.tx, self.c, self.d, self.ty]
            .iter()
            .all(|v| v.is_finite())
    }
}

pub(crate) fn error(message: &str) -> InferenceError {
    InferenceError::Runtime(message.into())
}

/// Require a finite, positive rectangle.
pub fn validate_roi(roi: Roi) -> Result<(), InferenceError> {
    if [
        roi.x,
        roi.y,
        roi.width,
        roi.height,
        roi.x + roi.width,
        roi.y + roi.height,
    ]
    .iter()
    .any(|v| !v.is_finite())
        || roi.width <= 0.0
        || roi.height <= 0.0
    {
        return Err(error("invalid ROI"));
    }
    Ok(())
}

/// Expand around the ROI center to the model aspect ratio, then apply padding.
pub fn roi_affine(
    roi: Roi,
    width: usize,
    height: usize,
    padding: f32,
) -> Result<Affine2D, InferenceError> {
    validate_roi(roi)?;
    if width == 0 || height == 0 || !padding.is_finite() || padding < 1.0 {
        return Err(error("invalid warp dimensions or padding"));
    }
    let aspect = width as f32 / height as f32;
    let w = roi.width.max(roi.height * aspect) * padding;
    let h = roi.height.max(roi.width / aspect) * padding;
    let affine = Affine2D {
        a: w / width as f32,
        b: 0.0,
        tx: roi.x + roi.width / 2.0 - w / 2.0,
        c: 0.0,
        d: h / height as f32,
        ty: roi.y + roi.height / 2.0 - h / 2.0,
    };
    if !affine.is_finite() {
        return Err(error("ROI expansion overflow"));
    }
    Ok(affine)
}

fn letterbox_geometry(
    roi: Roi,
    input: &InputSpec,
) -> Result<(Affine2D, [usize; 4]), InferenceError> {
    validate_roi(roi)?;
    input.validate()?;
    let [_, _, h, w] = input.shape;
    let scale = (w as f32 / roi.width).min(h as f32 / roi.height);
    let rw = (roi.width * scale).round().clamp(1.0, w as f32) as usize;
    let rh = (roi.height * scale).round().clamp(1.0, h as f32) as usize;
    let (left, top) = match input.pad_anchor {
        PadAnchor::TopLeft => (0, 0),
        PadAnchor::Center => ((w - rw) / 2, (h - rh) / 2),
    };
    let a = roi.width / rw as f32;
    let d = roi.height / rh as f32;
    let affine = Affine2D {
        a,
        b: 0.0,
        tx: roi.x - left as f32 * a,
        c: 0.0,
        d,
        ty: roi.y - top as f32 * d,
    };
    if !affine.is_finite() {
        return Err(error("letterbox coordinate overflow"));
    }
    Ok((affine, [left, top, rw, rh]))
}

/// Map detector box coordinates back through rounded keep-ratio resize and padding.
pub fn letterbox_affine(roi: Roi, input: &InputSpec) -> Result<Affine2D, InferenceError> {
    Ok(letterbox_geometry(roi, input)?.0)
}

fn letterbox(
    frame: &Frame,
    roi: Roi,
    input: &InputSpec,
    buffer: &mut Vec<f32>,
) -> Result<Affine2D, InferenceError> {
    let (affine, [left, top, rw, rh]) = letterbox_geometry(roi, input)?;
    let [_, _, h, w] = input.shape;
    buffer.resize(3 * w * h, 0.0);
    for channel in 0..3 {
        buffer[channel * w * h..(channel + 1) * w * h]
            .fill((input.pad_value[channel] - input.mean[channel]) / input.std[channel]);
    }
    // Resize follows half-pixel sampling with replicated source borders. Padding is
    // a separate operation, so the last resized row never blends into pad values.
    for y in top..top + rh {
        for x in left..left + rw {
            let (u, v) = affine.transform(x as f32 + 0.5, y as f32 + 0.5);
            let u = (u - 0.5).clamp(0.0, frame.size.width as f32 - 1.0);
            let v = (v - 0.5).clamp(0.0, frame.size.height as f32 - 1.0);
            let ux = u.floor() as i64;
            let vy = v.floor() as i64;
            let dx = u - u.floor();
            let dy = v - v.floor();
            let pixels = [
                pixel(frame, ux, vy),
                pixel(frame, (ux + 1).min(frame.size.width as i64 - 1), vy),
                pixel(frame, ux, (vy + 1).min(frame.size.height as i64 - 1)),
                pixel(
                    frame,
                    (ux + 1).min(frame.size.width as i64 - 1),
                    (vy + 1).min(frame.size.height as i64 - 1),
                ),
            ];
            for channel in 0..3 {
                let source = if input.color_order == ColorOrder::BGR {
                    2 - channel
                } else {
                    channel
                };
                let p = pixels.map(|p| p[source]);
                let value = (p[0] * (1.0 - dx) + p[1] * dx) * (1.0 - dy)
                    + (p[2] * (1.0 - dx) + p[3] * dx) * dy;
                buffer[channel * w * h + y * w + x] =
                    (value - input.mean[channel]) / input.std[channel];
            }
        }
    }
    Ok(affine)
}

fn validate_frame(frame: &Frame) -> Result<(), InferenceError> {
    let w = frame.size.width as usize;
    let h = frame.size.height as usize;
    let stride = frame.stride as usize;
    if frame.format == PixelFormat::Mjpeg {
        return Err(InferenceError::UnsupportedFormat);
    }
    if w == 0 || h == 0 {
        return Err(error("empty frame"));
    }
    let row = match frame.format {
        PixelFormat::Rgb8 => w.checked_mul(3),
        PixelFormat::Bgra8 => w.checked_mul(4),
        PixelFormat::Yuy2 if w.is_multiple_of(2) => w.checked_mul(2),
        PixelFormat::Nv12 if w.is_multiple_of(2) && h.is_multiple_of(2) => Some(w),
        _ => None,
    }
    .ok_or_else(|| error("invalid pixel format dimensions"))?;
    let rows = if frame.format == PixelFormat::Nv12 {
        h.checked_add(h / 2)
    } else {
        Some(h)
    };
    let bytes = rows
        .and_then(|rows| rows.checked_mul(stride))
        .ok_or_else(|| error("frame size overflow"))?;
    if stride < row || frame.data.len() < bytes {
        return Err(error("truncated frame or invalid stride"));
    }
    Ok(())
}

// Fixed BT.601 limited-range conversion. Frame contract has no colorimetry field.
fn yuv(y: u8, u: u8, v: u8) -> [f32; 3] {
    let y = 1.1643836 * (y as f32 - 16.0);
    let u = u as f32 - 128.0;
    let v = v as f32 - 128.0;
    [
        (y + 1.5960268 * v).clamp(0.0, 255.0),
        (y - 0.3917623 * u - 0.8129676 * v).clamp(0.0, 255.0),
        (y + 2.0172322 * u).clamp(0.0, 255.0),
    ]
}

fn pixel(frame: &Frame, x: i64, y: i64) -> [f32; 3] {
    if x < 0 || y < 0 || x >= frame.size.width as i64 || y >= frame.size.height as i64 {
        return [0.0; 3];
    }
    let x = x as usize;
    let y = y as usize;
    let row = y * frame.stride as usize;
    let data = &frame.data;
    match frame.format {
        PixelFormat::Rgb8 => {
            let p = row + 3 * x;
            [data[p] as f32, data[p + 1] as f32, data[p + 2] as f32]
        }
        PixelFormat::Bgra8 => {
            let p = row + 4 * x;
            [data[p + 2] as f32, data[p + 1] as f32, data[p] as f32]
        }
        PixelFormat::Nv12 => {
            let uv = frame.stride as usize * frame.size.height as usize
                + (y / 2) * frame.stride as usize
                + (x / 2) * 2;
            yuv(data[row + x], data[uv], data[uv + 1])
        }
        PixelFormat::Yuy2 => {
            let p = row + (x / 2) * 4;
            yuv(data[p + (x % 2) * 2], data[p + 1], data[p + 3])
        }
        PixelFormat::Mjpeg => [0.0; 3], // Rejected before sampling.
    }
}

/// Convert a validated frame pixel to RGB (0..255), honoring row stride.
pub fn rgb_pixel(frame: &Frame, x: u32, y: u32) -> Result<[f32; 3], InferenceError> {
    validate_frame(frame)?;
    if x >= frame.size.width || y >= frame.size.height {
        return Err(error("pixel out of bounds"));
    }
    Ok(pixel(frame, x as i64, y as i64))
}

/// Crop or letterbox, reorder and normalize using manifest geometry.
/// Affine crops use black borders; letterbox padding uses the manifest value.
pub fn preprocess(
    frame: &Frame,
    roi: Roi,
    input: &InputSpec,
    padding: f32,
    buffer: &mut Vec<f32>,
) -> Result<Affine2D, InferenceError> {
    input.validate()?;
    validate_frame(frame)?;
    if input.resize_mode == ResizeMode::Letterbox {
        return letterbox(frame, roi, input, buffer);
    }
    let [_, _, h, w] = input.shape;
    let affine = roi_affine(roi, w, h, padding)?;
    if [
        (0.0, 0.0),
        (w as f32, 0.0),
        (0.0, h as f32),
        (w as f32, h as f32),
    ]
    .iter()
    .map(|&(x, y)| affine.transform(x, y))
    .any(|(x, y)| !x.is_finite() || !y.is_finite())
    {
        return Err(error("warp coordinate overflow"));
    }
    buffer.resize(3 * w * h, 0.0);
    for y in 0..h {
        for x in 0..w {
            let (u, v) = affine.transform(x as f32, y as f32);
            let ux = u.floor() as i64;
            let vy = v.floor() as i64;
            let dx = u - u.floor();
            let dy = v - v.floor();
            let pixels = [
                pixel(frame, ux, vy),
                pixel(frame, ux.saturating_add(1), vy),
                pixel(frame, ux, vy.saturating_add(1)),
                pixel(frame, ux.saturating_add(1), vy.saturating_add(1)),
            ];
            for channel in 0..3 {
                let source = if input.color_order == ColorOrder::BGR {
                    2 - channel
                } else {
                    channel
                };
                let p = pixels.map(|p| p[source]);
                let value = (p[0] * (1.0 - dx) + p[1] * dx) * (1.0 - dy)
                    + (p[2] * (1.0 - dx) + p[3] * dx) * dy;
                buffer[channel * w * h + y * w + x] =
                    (value - input.mean[channel]) / input.std[channel];
            }
        }
    }
    Ok(affine)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{CameraKey, DeviceId, HostTime, ImageSize, TimestampKind};
    fn frame(format: PixelFormat, data: Vec<u8>, stride: u32) -> Frame {
        Frame {
            camera: CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            },
            sequence: 1,
            timestamp: HostTime(0),
            timestamp_kind: TimestampKind::Driver,
            delivered_at: HostTime(0),
            size: ImageSize {
                width: 2,
                height: 2,
            },
            format,
            stride,
            data: data.into(),
        }
    }
    #[test]
    fn letterbox_boxes_roundtrip_for_both_anchors_and_rounded_sizes() {
        let mut input: InputSpec = serde_json::from_str(r#"{"name":"input","shape":[1,3,416,416],"color_order":"BGR","mean":[0,0,0],"std":[1,1,1],"resize_mode":"letterbox","pad_value":[114,114,114],"pad_to_square":true,"size_divisor":32}"#).expect("input");
        for anchor in [PadAnchor::TopLeft, PadAnchor::Center] {
            input.pad_anchor = anchor;
            for (width, height) in [(1280.0, 720.0), (721.0, 1279.0)] {
                let source = Roi {
                    x: 0.0,
                    y: 0.0,
                    width,
                    height,
                };
                let affine = letterbox_affine(source, &input).expect("affine");
                let inverse = affine.inverse().expect("inverse");
                let corners = [(100.0, 50.0), (width - 50.0, height - 25.0)];
                let model = corners.map(|(x, y)| inverse.transform(x, y));
                let dets = [model[0].0, model[0].1, model[1].0, model[1].1, 0.9];
                let boxes = crate::postprocess::decode_detector(&dets, &[0], 0, 0.5, None, affine)
                    .expect("decode");
                assert_eq!(boxes.len(), 1);
                assert!((boxes[0].roi.x - 100.0).abs() < 0.001);
                assert!((boxes[0].roi.y - 50.0).abs() < 0.001);
                assert!((boxes[0].roi.width - (width - 150.0)).abs() < 0.001);
                assert!((boxes[0].roi.height - (height - 75.0)).abs() < 0.001);
                if anchor == PadAnchor::TopLeft {
                    assert_eq!((affine.tx, affine.ty), (0.0, 0.0));
                }
            }
        }
    }
    #[test]
    fn letterbox_keeps_bgr_edges_separate_from_114_padding() {
        let mut f = frame(PixelFormat::Rgb8, vec![10, 20, 30, 10, 20, 30], 6);
        f.size.height = 1;
        let mut input: InputSpec = serde_json::from_str(r#"{"name":"input","shape":[1,3,4,4],"color_order":"BGR","mean":[0,0,0],"std":[1,1,1],"resize_mode":"letterbox","pad_anchor":"top_left","pad_value":[114,114,114],"pad_to_square":true,"size_divisor":4}"#).expect("input");
        let roi = Roi {
            x: 0.0,
            y: 0.0,
            width: 2.0,
            height: 1.0,
        };
        let mut buffer = Vec::new();
        preprocess(&f, roi, &input, 1.0, &mut buffer).expect("preprocess");
        assert_eq!(&buffer[..8], &[30.0; 8]);
        assert_eq!(&buffer[8..16], &[114.0; 8]);
        assert_eq!(&buffer[16..24], &[20.0; 8]);
        assert_eq!(&buffer[32..40], &[10.0; 8]);
        input.pad_anchor = PadAnchor::Center;
        preprocess(&f, roi, &input, 1.0, &mut buffer).expect("preprocess");
        assert_eq!(&buffer[..4], &[114.0; 4]);
        assert_eq!(&buffer[4..12], &[30.0; 8]);
        assert_eq!(&buffer[12..16], &[114.0; 4]);
    }
    #[test]
    fn affine_roundtrip_and_aspect() {
        let a = roi_affine(
            Roi {
                x: 20.0,
                y: 10.0,
                width: 100.0,
                height: 200.0,
            },
            192,
            256,
            1.25,
        )
        .expect("warp");
        let (x, y) = a.transform(96.0, 128.0);
        assert!((x - 70.0).abs() < 1e-5 && (y - 110.0).abs() < 1e-5);
        let p = a.inverse().expect("inverse").transform(x, y);
        assert!((p.0 - 96.0).abs() < 1e-5 && (p.1 - 128.0).abs() < 1e-5);
        assert!((a.a - a.d).abs() < 1e-5);
        let rotated = Affine2D {
            a: 0.0,
            b: -2.0,
            tx: 10.0,
            c: 2.0,
            d: 0.0,
            ty: 20.0,
        };
        let p = rotated.transform(3.0, 4.0);
        assert_eq!(
            rotated.inverse().expect("inverse").transform(p.0, p.1),
            (3.0, 4.0)
        );
    }
    #[test]
    fn nv12_yuy2_pixel_checks_with_stride() {
        let nv12 = frame(
            PixelFormat::Nv12,
            vec![16, 235, 0, 0, 81, 81, 0, 0, 128, 128, 0, 0],
            4,
        );
        assert_eq!(rgb_pixel(&nv12, 0, 0).expect("black"), [0.0; 3]);
        assert!(
            rgb_pixel(&nv12, 1, 0)
                .expect("white")
                .iter()
                .all(|v| (*v - 255.0).abs() < 0.01)
        );
        let yuy2 = frame(
            PixelFormat::Yuy2,
            vec![81, 90, 81, 240, 0, 0, 81, 90, 81, 240, 0, 0],
            6,
        );
        let red = rgb_pixel(&yuy2, 1, 1).expect("red");
        assert!(red[0] > 254.0 && red[1] < 1.0 && red[2] < 1.0);
    }
    #[test]
    fn bilinear_normalization_reuse_and_formats() {
        let f = frame(
            PixelFormat::Rgb8,
            vec![0, 10, 20, 100, 10, 20, 100, 10, 20, 200, 10, 20],
            6,
        );
        let input = InputSpec {
            name: "input".into(),
            shape: [1, 3, 2, 2],
            color_order: ColorOrder::BGR,
            mean: [10.0, 0.0, 0.0],
            std: [2.0, 1.0, 1.0],
            resize_mode: ResizeMode::default(),
            pad_anchor: PadAnchor::default(),
            pad_value: [0.0; 3],
            pad_to_square: false,
            size_divisor: 1,
        };
        let mut buffer = Vec::with_capacity(12);
        let pointer = buffer.as_ptr();
        preprocess(
            &f,
            Roi {
                x: 0.5,
                y: 0.5,
                width: 2.0,
                height: 2.0,
            },
            &input,
            1.0,
            &mut buffer,
        )
        .expect("warp");
        assert_eq!(buffer.as_ptr(), pointer);
        assert_eq!(buffer[0], 5.0);
        assert_eq!(buffer[8], 100.0);
        let bgra = frame(
            PixelFormat::Bgra8,
            vec![
                20, 10, 0, 255, 20, 10, 0, 255, 20, 10, 0, 255, 20, 10, 0, 255,
            ],
            8,
        );
        assert_eq!(rgb_pixel(&bgra, 0, 0).expect("pixel"), [0.0, 10.0, 20.0]);
        let bad = frame(PixelFormat::Nv12, vec![0; 3], 2);
        assert!(rgb_pixel(&bad, 0, 0).is_err());
        let jpeg = frame(PixelFormat::Mjpeg, vec![], 0);
        assert!(matches!(
            rgb_pixel(&jpeg, 0, 0),
            Err(InferenceError::UnsupportedFormat)
        ));
    }
}
