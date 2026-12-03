use mocap_steamvr_link::{MAX_ABS_POSITION_M, Pose};

// These layouts match driver.cpp. Use integers for flags across the ABI.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct TrackerSample {
    pub position: [f32; 3],
    pub rotation: [f32; 4],
    pub valid: u32,
    pub connected: u32,
}

impl TrackerSample {
    pub(crate) fn new(pose: Option<Pose>, connected: bool) -> Self {
        let valid = u32::from(pose.is_some());
        let Pose { position, rotation } = pose.unwrap_or(Pose::IDENTITY);
        Self {
            position,
            rotation,
            valid,
            connected: u32::from(connected),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub(crate) struct RawPose {
    pub matrix: [[f32; 4]; 3],
    pub valid: u32,
}

impl RawPose {
    pub(crate) fn pose(self) -> Option<Pose> {
        if self.valid != 1 || !self.matrix.iter().flatten().all(|v| v.is_finite()) {
            return None;
        }
        let position = self.matrix.map(|row| row[3]);
        if position.iter().any(|v| v.abs() > MAX_ABS_POSITION_M) {
            return None;
        }
        let [[a, b, c, _], [d, e, f, _], [g, h, i, _]] = self.matrix.map(|row| row.map(f64::from));

        // Reject degenerate bases and reflections. Allow small rounding error in
        // the native matrix, then normalize the resulting quaternion.
        let determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        let row_norms = [
            a * a + b * b + c * c,
            d * d + e * e + f * f,
            g * g + h * h + i * i,
        ];
        if [determinant, row_norms[0], row_norms[1], row_norms[2]]
            .iter()
            .any(|v| (v - 1.0).abs() > 0.02)
        {
            return None;
        }

        // Use the dominant vector component when the scalar component is small.
        let trace = a + e + i;
        let rotation = if trace > 0.0 {
            let s = 2.0 * (1.0 + trace).sqrt();
            [(h - f) / s, (c - g) / s, (d - b) / s, s / 4.0]
        } else if a >= e && a >= i {
            let s = 2.0 * (1.0 + a - e - i).sqrt();
            [s / 4.0, (b + d) / s, (c + g) / s, (h - f) / s]
        } else if e >= i {
            let s = 2.0 * (1.0 + e - a - i).sqrt();
            [(b + d) / s, s / 4.0, (f + h) / s, (c - g) / s]
        } else {
            let s = 2.0 * (1.0 + i - a - e).sqrt();
            [(c + g) / s, (f + h) / s, s / 4.0, (d - b) / s]
        };
        let norm = rotation.iter().map(|v| v * v).sum::<f64>().sqrt();
        Some(Pose {
            position,
            rotation: rotation.map(|v| (v / norm) as f32),
        })
    }
}

#[repr(C)]
#[derive(Default)]
pub(crate) struct RawFrame {
    pub devices: [RawPose; 3],
    pub echoes: [RawPose; 3],
}

const _: () = {
    assert!(size_of::<TrackerSample>() == 36);
    assert!(size_of::<RawPose>() == 52);
    assert!(size_of::<RawFrame>() == 312);
};

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::{FRAC_1_SQRT_2, PI};

    fn raw(yaw: f32) -> RawPose {
        let (s, c) = yaw.sin_cos();
        RawPose {
            matrix: [[c, 0.0, s, 0.5], [0.0, 1.0, 0.0, 1.2], [-s, 0.0, c, -0.8]],
            valid: 1,
        }
    }

    fn assert_rotation(sample: RawPose, expected: [f32; 4]) {
        let pose = sample.pose().expect("rotation should be valid");
        assert_eq!(pose.position, [0.5, 1.2, -0.8]);
        let dot: f32 = pose
            .rotation
            .iter()
            .zip(expected)
            .map(|(&a, b)| a * b)
            .sum();
        assert!((dot.abs() - 1.0).abs() < 1e-6);
        assert!((pose.rotation.iter().map(|q| q * q).sum::<f32>() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn identity_and_quarter_turn_keep_raw_axes_and_position() {
        assert_rotation(raw(0.0), Pose::IDENTITY.rotation);
        assert_rotation(raw(PI / 2.0), [0.0, FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2]);
    }

    #[test]
    fn half_turns_and_near_zero_trace_denominator() {
        for axis in 0..3 {
            let mut sample = raw(0.0);
            for row in 0..3 {
                sample.matrix[row][row] = if row == axis { 1.0 } else { -1.0 };
            }
            let mut rotation = [0.0; 4];
            rotation[axis] = 1.0;
            assert_rotation(sample, rotation);
        }
        let yaw = PI - 1e-5;
        let (s, c) = (yaw / 2.0).sin_cos();
        assert_rotation(raw(yaw), [0.0, s, 0.0, c]);
    }

    #[test]
    fn rejects_untracked_corrupt_and_near_singular_matrices() {
        let mut sample = raw(0.0);
        sample.valid = 0;
        assert!(sample.pose().is_none());
        sample.valid = 1;
        sample.matrix[0][0] = 1e-7;
        assert!(sample.pose().is_none());
        sample.matrix[0][0] = -1.0;
        assert!(sample.pose().is_none());
        sample.matrix[0][0] = f32::NAN;
        assert!(sample.pose().is_none());
        sample.matrix[0][0] = 1.0;
        sample.matrix[0][3] = MAX_ABS_POSITION_M + 1.0;
        assert!(sample.pose().is_none());
    }
}
