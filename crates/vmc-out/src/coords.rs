//! Pure right-handed to Unity left-handed basis conversion.

use mocap_core::{Quat, Vec3};
use nalgebra::Quaternion;

/// Reflect a position with S = diag(1, 1, -1).
pub fn reflect_position(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, -p.z)
}

/// Quaternion form of S R S; preserves the input quaternion's hemisphere.
pub fn reflect_rotation(q: Quat) -> Quat {
    let q = q.quaternion();
    Quat::new_unchecked(Quaternion::new(q.w, -q.i, -q.j, q.k))
}
