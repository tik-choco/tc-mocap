use crate::{Quat, Vec3};
use nalgebra::{Point3, Vector2};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ImageSize {
    pub width: u32,
    pub height: u32,
}

/// OpenCV 5-parameter Brown-Conrady model (k1, k2, p1, p2, k3).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Distortion {
    pub k1: f64,
    pub k2: f64,
    pub p1: f64,
    pub p2: f64,
    pub k3: f64,
}

/// Pinhole intrinsics for one exact (resolution, crop, lens, focus) configuration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Intrinsics {
    pub size: ImageSize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub distortion: Distortion,
    /// Bumped on every recalibration; observations carry the revision they assume.
    pub revision: u32,
}

/// World -> camera rigid transform: `x_cam = rotation * x_world + translation`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Extrinsics {
    pub rotation: Quat,
    pub translation: Vec3,
}

impl Extrinsics {
    pub fn identity() -> Self {
        Self {
            rotation: Quat::identity(),
            translation: Vec3::zeros(),
        }
    }
    pub fn world_to_camera(&self, p: &Point3<f64>) -> Point3<f64> {
        Point3::from(self.rotation * p.coords + self.translation)
    }
    pub fn camera_to_world(&self, p: &Point3<f64>) -> Point3<f64> {
        Point3::from(self.rotation.inverse() * (p.coords - self.translation))
    }
    /// Camera centre in world coordinates.
    pub fn center(&self) -> Point3<f64> {
        Point3::from(-(self.rotation.inverse() * self.translation))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CameraModel {
    pub intrinsics: Intrinsics,
    pub extrinsics: Extrinsics,
}

impl Intrinsics {
    /// Normalised (undistorted) camera coords -> distorted pixel.
    pub fn distort_normalized(&self, x: f64, y: f64) -> Vector2<f64> {
        let d = &self.distortion;
        let r2 = x * x + y * y;
        let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
        let xd = x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
        let yd = y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
        Vector2::new(self.fx * xd + self.cx, self.fy * yd + self.cy)
    }

    /// Distorted pixel -> normalised undistorted camera coords (fixed-point inverse).
    pub fn undistort_pixel(&self, u: f64, v: f64) -> Vector2<f64> {
        let xd = (u - self.cx) / self.fx;
        let yd = (v - self.cy) / self.fy;
        let d = &self.distortion;
        let (mut x, mut y) = (xd, yd);
        for _ in 0..20 {
            let r2 = x * x + y * y;
            let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
            let dx = 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
            let dy = d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
            x = (xd - dx) / radial;
            y = (yd - dy) / radial;
        }
        Vector2::new(x, y)
    }
}

impl CameraModel {
    /// World point -> distorted pixel. `None` if the point is not in front of the camera.
    pub fn project(&self, p_world: &Point3<f64>) -> Option<Vector2<f64>> {
        let pc = self.extrinsics.world_to_camera(p_world);
        if pc.z <= 1e-9 {
            return None;
        }
        Some(self.intrinsics.distort_normalized(pc.x / pc.z, pc.y / pc.z))
    }

    /// Unit ray direction in world coordinates through a distorted pixel.
    pub fn pixel_ray_world(&self, u: f64, v: f64) -> Vec3 {
        let n = self.intrinsics.undistort_pixel(u, v);
        let dir_cam = Vec3::new(n.x, n.y, 1.0).normalize();
        self.extrinsics.rotation.inverse() * dir_cam
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn cam() -> CameraModel {
        CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 720,
                },
                fx: 900.0,
                fy: 905.0,
                cx: 640.0,
                cy: 360.0,
                distortion: Distortion {
                    k1: -0.1,
                    k2: 0.02,
                    p1: 0.001,
                    p2: -0.0005,
                    k3: 0.0,
                },
                revision: 1,
            },
            extrinsics: Extrinsics {
                rotation: Quat::from_euler_angles(0.1, -0.2, 0.05),
                translation: Vec3::new(0.1, -0.3, 2.5),
            },
        }
    }

    #[test]
    fn distort_undistort_roundtrip() {
        let c = cam();
        let px = c.intrinsics.distort_normalized(0.2, -0.15);
        let n = c.intrinsics.undistort_pixel(px.x, px.y);
        assert_relative_eq!(n.x, 0.2, epsilon = 1e-9);
        assert_relative_eq!(n.y, -0.15, epsilon = 1e-9);
    }

    #[test]
    fn ray_passes_through_projected_point() {
        let c = cam();
        let p = Point3::new(0.3, 0.8, -0.4);
        let px = c.project(&p).unwrap();
        let ray = c.pixel_ray_world(px.x, px.y);
        let to_p = (p - c.extrinsics.center()).normalize();
        assert_relative_eq!(ray.dot(&to_p), 1.0, epsilon = 1e-9);
    }
}
