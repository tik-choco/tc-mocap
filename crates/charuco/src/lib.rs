//! Dependency-free ChArUco detection with OpenCV 4.12 ChArUco coordinates.
#![cfg_attr(not(target_arch = "wasm32"), forbid(unsafe_code))]
#![deny(unsafe_code)]

mod detect;
mod dictionary;
mod geometry;
mod image;
mod svg;
#[cfg(target_arch = "wasm32")]
#[allow(unsafe_code)]
mod wasm;

pub use image::{GrayImage, RgbaGray};
pub use svg::render_board_svg;

/// Supported marker dictionary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dictionary {
    Aruco4x4_50,
}

/// OpenCV's default (non-legacy) ChArUco board, origin at its outer top-left.
#[derive(Debug, Clone, Copy)]
pub struct BoardSpec {
    pub squares_x: u32,
    pub squares_y: u32,
    pub square_len: f32,
    pub marker_len: f32,
    pub dictionary: Dictionary,
}

impl BoardSpec {
    /// Validate dimensions and dictionary capacity (50 unique markers).
    pub fn validate(&self) -> Result<(), Error> {
        if !(2..=50).contains(&self.squares_x)
            || !(2..=50).contains(&self.squares_y)
            || self.squares_x * self.squares_y / 2 > 50
            || !self.square_len.is_finite()
            || !self.marker_len.is_finite()
            || self.square_len <= 0.0
            || self.marker_len <= 0.0
            || self.marker_len >= self.square_len
        {
            return Err(Error::InvalidBoard);
        }
        Ok(())
    }

    pub(crate) fn marker_squares(&self) -> Vec<(u32, u32)> {
        (0..self.squares_y)
            .flat_map(|y| {
                (0..self.squares_x).filter_map(move |x| ((x + y) % 2 == 1).then_some((x, y)))
            })
            .collect()
    }
}

/// An inner chessboard intersection, with row-major OpenCV ID.
/// Pixel-centre coordinates: the centre of the top-left pixel is (0, 0); see the crate README.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Corner {
    pub id: u32,
    pub u: f32,
    pub v: f32,
}

/// Numeric diagnostics only; never contains image bytes.
#[derive(Debug, Clone, Default)]
pub struct DetectionStats {
    pub markers_found: usize,
    pub marker_ids: Vec<u32>,
    pub candidates_examined: usize,
    /// True when a work limit was reached; incomplete results are rejected.
    pub work_limit_reached: bool,
}

/// Detected board corners and numeric diagnostics.
#[derive(Debug, Clone, Default)]
pub struct Detection {
    pub corners: Vec<Corner>,
    pub stats: DetectionStats,
}

/// Bounded marker search parameters; subpixel refinement uses the original image.
#[derive(Debug, Clone, Copy)]
pub struct DetectorConfig {
    pub max_dimension: usize,
    pub max_candidates: usize,
    /// OpenCV default correctionRate=0.6 rounds down to zero for this dictionary.
    pub max_hamming: u32,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            max_dimension: 960,
            max_candidates: 4096,
            max_hamming: 0,
        }
    }
}

/// Invalid input or detector configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidImage,
    InvalidBoard,
    InvalidConfig,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidImage => "invalid image layout or dimensions",
            Self::InvalidBoard => "invalid board dimensions",
            Self::InvalidConfig => "invalid detector configuration",
        })
    }
}
impl std::error::Error for Error {}

/// Detect markers, interpolate adjacent board intersections, and refine at full resolution.
pub fn detect(
    image: GrayImage<'_>,
    board: &BoardSpec,
    config: &DetectorConfig,
) -> Result<Detection, Error> {
    board.validate()?;
    if !(64..=2048).contains(&config.max_dimension)
        || !(1..=16384).contains(&config.max_candidates)
        || config.max_hamming > 1
    {
        return Err(Error::InvalidConfig);
    }
    Ok(detect::detect(image, board, config))
}

#[cfg(test)]
mod tests;
