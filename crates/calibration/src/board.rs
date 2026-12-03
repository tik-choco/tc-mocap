use crate::{CalibrationError, Result};
use mocap_core::Point3;
use serde::{Deserialize, Serialize};

/// Metric checkerboard geometry; marker decoding belongs to the backend.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Board {
    pub squares_x: u32,
    pub squares_y: u32,
    pub square_size_m: f64,
    pub marker_size_m: f64,
    pub board_id: String,
}

/// An inner checkerboard intersection with a row-major stable id.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoardCorner {
    pub id: u32,
    pub position: Point3,
}

impl Board {
    /// Validate physical dimensions and bounded corner count.
    pub fn validate(&self) -> Result<()> {
        if !(2..=256).contains(&self.squares_x)
            || !(2..=256).contains(&self.squares_y)
            || !self.square_size_m.is_finite()
            || !self.marker_size_m.is_finite()
            || self.square_size_m <= 0.0
            || self.marker_size_m <= 0.0
            || self.marker_size_m >= self.square_size_m
            || !(self.square_size_m * self.squares_x.max(self.squares_y) as f64).is_finite()
            || self.board_id.is_empty()
            || self.board_id.len() > 128
        {
            return Err(CalibrationError::InvalidInput("board definition"));
        }
        Ok(())
    }

    /// Inner corners on z=0, with origin at the outer board corner.
    pub fn corners(&self) -> Result<Vec<BoardCorner>> {
        self.validate()?;
        Ok((1..self.squares_y)
            .flat_map(|y| {
                (1..self.squares_x).map(move |x| BoardCorner {
                    id: (y - 1) * (self.squares_x - 1) + x - 1,
                    position: Point3::new(
                        x as f64 * self.square_size_m,
                        y as f64 * self.square_size_m,
                        0.0,
                    ),
                })
            })
            .collect())
    }
}
