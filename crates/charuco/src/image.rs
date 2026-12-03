use crate::Error;

/// Validated borrowed grayscale/luma view; YUY2 uses a two-byte pixel step.
#[derive(Debug, Clone, Copy)]
pub struct GrayImage<'a> {
    pub(crate) width: usize,
    pub(crate) height: usize,
    stride: usize,
    step: usize,
    data: &'a [u8],
}

impl<'a> GrayImage<'a> {
    /// Create an 8-bit grayscale view. Padding after the final pixel is optional.
    pub fn new(width: usize, height: usize, stride: usize, data: &'a [u8]) -> Result<Self, Error> {
        Self::with_step(width, height, stride, 1, data)
    }
    /// Borrow the NV12 Y plane, ignoring chroma without copying.
    pub fn from_nv12(
        width: usize,
        height: usize,
        stride: usize,
        data: &'a [u8],
    ) -> Result<Self, Error> {
        Self::new(width, height, stride, data)
    }
    /// Borrow every other byte of packed YUY2 without copying.
    pub fn from_yuy2(
        width: usize,
        height: usize,
        stride: usize,
        data: &'a [u8],
    ) -> Result<Self, Error> {
        if !width.is_multiple_of(2) {
            return Err(Error::InvalidImage);
        }
        Self::with_step(width, height, stride, 2, data)
    }
    fn with_step(
        width: usize,
        height: usize,
        stride: usize,
        step: usize,
        data: &'a [u8],
    ) -> Result<Self, Error> {
        if width == 0
            || height == 0
            || width > 8192
            || height > 8192
            || width.saturating_mul(height) > 16_777_216
            || stride < width * step
        {
            return Err(Error::InvalidImage);
        }
        let end = (height - 1)
            .checked_mul(stride)
            .and_then(|n| n.checked_add((width - 1) * step + 1))
            .ok_or(Error::InvalidImage)?;
        if data.len() < end {
            return Err(Error::InvalidImage);
        }
        Ok(Self {
            width,
            height,
            stride,
            step,
            data,
        })
    }
    /// Width of the validated image in pixels.
    pub fn width(&self) -> usize {
        self.width
    }
    /// Height of the validated image in pixels.
    pub fn height(&self) -> usize {
        self.height
    }
    pub(crate) fn at(&self, x: usize, y: usize) -> u8 {
        self.data[y * self.stride + x * self.step]
    }
    pub(crate) fn sample(&self, x: f64, y: f64) -> f64 {
        let x = x.clamp(0., (self.width - 1) as f64);
        let y = y.clamp(0., (self.height - 1) as f64);
        let ix = x as usize;
        let iy = y as usize;
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let nx = (ix + 1).min(self.width - 1);
        let ny = (iy + 1).min(self.height - 1);
        (1. - fy) * ((1. - fx) * self.at(ix, iy) as f64 + fx * self.at(nx, iy) as f64)
            + fy * ((1. - fx) * self.at(ix, ny) as f64 + fx * self.at(nx, ny) as f64)
    }
}

/// Owned grayscale conversion of canvas RGBA data (alpha is ignored).
pub struct RgbaGray {
    width: usize,
    height: usize,
    pixels: Vec<u8>,
}
impl RgbaGray {
    /// Convert RGB using fixed-point luminance, with validated row stride.
    pub fn new(width: usize, height: usize, stride: usize, rgba: &[u8]) -> Result<Self, Error> {
        let layout = GrayImage::with_step(width, height, stride, 4, rgba)?;
        let end = (height - 1)
            .checked_mul(stride)
            .and_then(|n| n.checked_add(width * 4))
            .ok_or(Error::InvalidImage)?;
        if rgba.len() < end {
            return Err(Error::InvalidImage);
        }
        let mut pixels = Vec::with_capacity(width * height);
        for y in 0..height {
            for x in 0..width {
                let offset = y * layout.stride + x * 4;
                pixels.push(
                    ((77 * rgba[offset] as u32
                        + 150 * rgba[offset + 1] as u32
                        + 29 * rgba[offset + 2] as u32
                        + 128)
                        >> 8) as u8,
                );
            }
        }
        Ok(Self {
            width,
            height,
            pixels,
        })
    }
    /// Borrow the converted pixels.
    pub fn view(&self) -> GrayImage<'_> {
        GrayImage {
            width: self.width,
            height: self.height,
            stride: self.width,
            step: 1,
            data: &self.pixels,
        }
    }
}
