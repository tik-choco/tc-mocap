//! Internal right-handed frame to Unity frame conversions.

use mocap_core::{Mat3, Pose3, Quat, Vec3};
use nalgebra::Rotation3;

/// Reflect a position across the XY plane; this conversion is its own inverse.
pub fn reflect_position(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, -p.z)
}

/// Change the whole rotation's basis using `S R S`, where `S = diag(1, 1, -1)`.
pub fn reflect_rotation(q: Quat) -> Quat {
    let s = Mat3::from_diagonal(&Vec3::new(1.0, 1.0, -1.0));
    let r = s * q.to_rotation_matrix().matrix() * s;
    Quat::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r))
}

/// Encode Unity XYZ degrees, applying rotations Z, then X, then Y.
pub fn unity_euler_degrees(q: Quat) -> Vec3 {
    let r = q.to_rotation_matrix();
    let m = r.matrix();
    let cx = m[(1, 0)].hypot(m[(1, 1)]);
    let x = (-m[(1, 2)]).atan2(cx);
    let (y, z) = if cx > 1e-10 {
        (m[(0, 2)].atan2(m[(2, 2)]), m[(1, 0)].atan2(m[(1, 1)]))
    } else {
        // At either pole, choose Z = 0 and preserve the remaining combined angle.
        ((-m[(2, 0)]).atan2(m[(0, 0)]), 0.0)
    };
    Vec3::new(x.to_degrees(), y.to_degrees(), z.to_degrees())
}

/// Decode Unity XYZ degrees with `q = qY * qX * qZ`.
pub fn unity_rotation(euler: Vec3) -> Quat {
    let qx = Quat::from_axis_angle(&Vec3::x_axis(), euler.x.to_radians());
    let qy = Quat::from_axis_angle(&Vec3::y_axis(), euler.y.to_radians());
    let qz = Quat::from_axis_angle(&Vec3::z_axis(), euler.z.to_radians());
    qy * qx * qz
}

/// Convert an internal pose into Unity position and XYZ Euler degrees.
pub fn to_unity(pose: Pose3) -> (Vec3, Vec3) {
    (
        reflect_position(pose.position),
        unity_euler_degrees(reflect_rotation(pose.rotation)),
    )
}

/// Convert Unity position and XYZ Euler degrees into an internal pose.
pub fn from_unity(position: Vec3, euler: Vec3) -> Pose3 {
    Pose3 {
        position: reflect_position(position),
        rotation: reflect_rotation(unity_rotation(euler)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn translation_goldens() {
        for (internal, unity) in [
            ([0., 0., -1.], [0., 0., 1.]), // forward
            ([0., 0., 1.], [0., 0., -1.]), // backward
            ([-1., 0., 0.], [-1., 0., 0.]),
            ([1., 0., 0.], [1., 0., 0.]),
            ([0., 1., 0.], [0., 1., 0.]),
        ] {
            assert_eq!(reflect_position(Vec3::from(internal)), Vec3::from(unity));
        }
    }

    #[test]
    fn rotation_goldens_and_combined_order() {
        let yaw = Quat::from_axis_angle(&Vec3::y_axis(), -90_f64.to_radians());
        let pitch = Quat::from_axis_angle(&Vec3::x_axis(), -30_f64.to_radians());
        let roll = Quat::from_axis_angle(&Vec3::z_axis(), 45_f64.to_radians());
        for (q, expected) in [
            (yaw, Vec3::new(0., 90., 0.)),
            (pitch, Vec3::new(30., 0., 0.)),
            (roll, Vec3::new(0., 0., 45.)),
            (yaw * pitch * roll, Vec3::new(30., 90., 45.)),
        ] {
            assert_relative_eq!(
                unity_euler_degrees(reflect_rotation(q)),
                expected,
                epsilon = 1e-9
            );
        }
        // Internal forward (-Z) turns right (+X) under this yaw.
        assert_relative_eq!(yaw * -Vec3::z(), Vec3::x(), epsilon = 1e-9);
        assert!((pitch * -Vec3::z()).y < 0.);
    }

    #[test]
    fn roundtrip_grid_including_gimbal_poles() {
        for x in [
            -180., -100., -90., -89.999999, -30., 0., 30., 89.999999, 90., 100., 180.,
        ] {
            for y in [-170., -90., 0., 47., 180.] {
                for z in [-145., -45., 0., 76., 180.] {
                    let q = unity_rotation(Vec3::new(x, y, z));
                    let decoded = unity_rotation(unity_euler_degrees(q));
                    assert!(q.angle_to(&decoded) < 1e-7, "failed at {x}, {y}, {z}");
                    assert!(reflect_rotation(reflect_rotation(q)).angle_to(&q) < 1e-9);
                    let p = Pose3 {
                        position: Vec3::new(x, y, z),
                        rotation: q,
                    };
                    let (position, angles) = to_unity(p);
                    let recovered = from_unity(position, angles);
                    assert_eq!(recovered.position, p.position);
                    assert!(recovered.rotation.angle_to(&q) < 1e-7);
                }
            }
        }
    }
}
