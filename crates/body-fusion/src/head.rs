//! Bounded head-only estimation; never feeds back into body joints or trackers.
use crate::{Camera, FusionConfig, JointEstimate2D, JointPose, buffer::seconds, geometry};
use mocap_core::{
    CameraModel, HeadEstimate, HeadSource, HostTime, JOINT_COUNT, Joint, Point3, Quat,
    TrackingMode, TrackingQuality, Vec3, VrPoseSample,
};
use nalgebra::{Matrix3, Rotation3, SMatrix, SVector, Vector2};

// Generic metric face, ear-midpoint origin. Individual face shape remains a prior.
pub(super) const FACE: [[f64; 3]; 14] = [
    [-0.018, 0.008, -0.075],
    [-0.046, 0.008, -0.070],
    [0.018, 0.008, -0.075],
    [0.046, 0.008, -0.070],
    [-0.030, -0.052, -0.078],
    [0.030, -0.052, -0.078],
    [0.0, 0.008, -0.082],
    [0.0, -0.025, -0.108],
    [0.0, -0.100, -0.060],
    [0.0, -0.025, -0.108],
    [-0.032, 0.008, -0.0725],
    [0.032, 0.008, -0.0725],
    [-0.07875, 0.0, 0.0],
    [0.07875, 0.0, 0.0],
];
const BODY: [Joint; 5] = [
    Joint::Nose,
    Joint::LeftEye,
    Joint::RightEye,
    Joint::LeftEar,
    Joint::RightEar,
];

pub(super) struct Head {
    last: Option<HeadEstimate>,
    observed: Option<HostTime>,
    scale: f64,
    angular_speed: f64,
}
impl Default for Head {
    fn default() -> Self {
        Self {
            last: None,
            observed: None,
            scale: 1.0,
            angular_speed: 0.0,
        }
    }
}

#[derive(Clone, Copy)]
struct Fit {
    rotation: Quat,
    origin: Vec3,
    weight: f64,
    time: HostTime,
    mode: TrackingMode,
    quality: TrackingQuality,
}

impl Head {
    pub fn update(
        &mut self,
        cameras: &[Camera],
        joints: &[JointPose; JOINT_COUNT],
        vr: &[Option<VrPoseSample>; 3],
        time: HostTime,
        config: &FusionConfig,
    ) -> Option<HeadEstimate> {
        let fresh_vr =
            vr[0].filter(|v| (0.0..=config.vr_max_age_s).contains(&seconds(time, v.received_at)));
        let measurement = if let Some(vr) = fresh_vr {
            Some((
                vr.pose.rotation,
                HeadSource::Vr,
                TrackingQuality::Good,
                TrackingMode::Inferred,
                vr.received_at,
            ))
        } else {
            self.learn_scale(joints);
            let coarse = body_rotation(joints, time);
            let chest = chest_rotation(joints);
            let initial = self
                .last
                .filter(|_| self.observed.is_some_and(|t| seconds(time, t) < 0.4))
                .map(|h| h.rotation)
                .or(coarse.map(|c| c.0))
                .or(chest)
                .unwrap_or_else(Quat::identity);
            self.face(cameras, joints, time, config, initial, chest)
                .map(|f| (f.rotation, HeadSource::Face, f.quality, f.mode, f.time))
                .or_else(|| {
                    coarse.map(|(q, t, mode)| {
                        (q, HeadSource::Body, TrackingQuality::Degraded, mode, t)
                    })
                })
        };
        if let Some((rotation, source, quality, mode, at)) = measurement
            && self
                .observed
                .is_none_or(|old| at > old || self.last.is_some_and(|h| h.source != source))
        {
            let mut rotation = rotation;
            if let (Some(last), Some(old)) = (self.last, self.observed) {
                let dt = seconds(at, old).clamp(1.0 / 240.0, 0.1);
                let speed = last.rotation.angle_to(&rotation) / dt;
                self.angular_speed += (speed - self.angular_speed) * 0.25;
                let cutoff = 7.0 + 1.5 * self.angular_speed;
                let alpha = 1.0 - (-std::f64::consts::TAU * cutoff * dt).exp();
                // VR is already filtered by its source. Keep its orientation exact.
                if source != HeadSource::Vr {
                    rotation = last.rotation.slerp(&rotation, alpha);
                }
                if last.rotation.coords.dot(&rotation.coords) < 0.0 {
                    rotation = Quat::new_unchecked(-rotation.into_inner());
                }
            }
            self.observed = Some(at);
            self.last = Some(HeadEstimate {
                rotation,
                source,
                quality,
                mode,
                time,
                observation_age_s: seconds(time, at).max(0.0) as f32,
            });
        }
        let mut result = self.last?;
        let age = seconds(time, self.observed?);
        if !(0.0..=0.4).contains(&age) {
            self.last = None;
            self.observed = None;
            return None;
        }
        result.time = time;
        result.observation_age_s = age as f32;
        if measurement.is_none() || age > 0.1 {
            result.mode = TrackingMode::Predicted;
            result.quality = TrackingQuality::Degraded;
        }
        Some(result)
    }

    fn learn_scale(&mut self, joints: &[JointPose; JOINT_COUNT]) {
        let l = joints[Joint::LeftEar.index()];
        let r = joints[Joint::RightEar.index()];
        if l.mode == TrackingMode::MultiView
            && r.mode == TrackingMode::MultiView
            && l.quality == TrackingQuality::Good
            && r.quality == TrackingQuality::Good
            && let (Some(l), Some(r)) = (l.position, r.position)
        {
            let scale = (l - r).norm() / 0.1575;
            if (0.7..1.35).contains(&scale) {
                self.scale += 0.01 * (scale - self.scale);
            }
        }
    }

    fn face(
        &self,
        cameras: &[Camera],
        joints: &[JointPose; JOINT_COUNT],
        time: HostTime,
        config: &FusionConfig,
        initial: Quat,
        chest: Option<Quat>,
    ) -> Option<Fit> {
        // Bound per-frame geometry to the four freshest/highest-weight cameras.
        let mut chosen: [Option<&Camera>; 4] = [None; 4];
        for camera in cameras {
            let Some(at) = camera.details.time else {
                continue;
            };
            if camera.weight <= 0.0
                || !(0.0..=config.buffer.nearest_limit_s.min(0.1)).contains(&seconds(time, at))
                || camera.details.uncertainty_s > 0.03
            {
                continue;
            }
            if camera.details.points[42..]
                .iter()
                .flatten()
                .filter(|p| f64::from(p.score) >= config.min_score)
                .count()
                < 4
            {
                continue;
            }
            for slot in 0..4 {
                if chosen[slot].is_none_or(|old| camera.weight > old.weight) {
                    for next in (slot + 1..4).rev() {
                        chosen[next] = chosen[next - 1];
                    }
                    chosen[slot] = Some(camera);
                    break;
                }
            }
        }
        let mut observations = [[None; 14]; 4];
        for (i, camera) in chosen.iter().enumerate() {
            let Some(camera) = camera else {
                continue;
            };
            let at = camera.details.time?;
            for (k, slot) in observations[i].iter_mut().take(9).enumerate() {
                *slot = camera.details.points[k + 42]
                    .filter(|p| f64::from(p.score) >= config.min_score)
                    .map(|p| JointEstimate2D {
                        pixel: Vector2::new(f64::from(p.u), f64::from(p.v)),
                        score: f64::from(p.score),
                        observation_time: at,
                        time_uncertainty_s: camera.details.uncertainty_s,
                        interpolated: false,
                    });
            }
            for (k, joint) in BODY.iter().enumerate() {
                observations[i][k + 9] = camera
                    .buffer
                    .estimate(at, *joint, 0.0)
                    .filter(|e| e.score >= config.min_score);
            }
        }
        let mut points = [None; 14];
        let mut latest = HostTime(i64::MIN);
        let mut good_face_points = 0;
        for (k, point) in points.iter_mut().enumerate() {
            let views = std::array::from_fn(|i| {
                let camera = chosen[i]?;
                let v = geometry::View::new(
                    camera.model,
                    observations[i][k]?,
                    camera_weight(camera, time, config),
                );
                v.is_valid().then_some(v)
            });
            if let Some(m) = geometry::triangulate_detail(&views, config) {
                *point = Some(m.position);
                latest = latest.max(m.time);
                good_face_points += usize::from(k < 9 && m.quality == TrackingQuality::Good);
            }
        }
        let multi = (points[..9].iter().flatten().count() >= 4)
            .then(|| rigid_fit(&points, self.scale))
            .flatten()
            .filter(|f| plausible(f.0, chest));
        let seed = multi.map_or(initial, |f| f.0);
        let origin = multi
            .map(|f| f.1)
            .or_else(|| {
                let l = joints[Joint::LeftEar.index()].position?;
                let r = joints[Joint::RightEar.index()].position?;
                Some((l + r) * 0.5)
            })
            .or_else(|| {
                joints[Joint::Nose.index()]
                    .position
                    .map(|n| n - seed * Vec3::from(FACE[9]) * self.scale)
            });
        let mut combined = multi.map(|(rotation, origin, error, count)| Fit {
            rotation,
            origin,
            weight: f64::from(count) / (1.0 + (error / 0.01).powi(2)),
            time: latest,
            mode: TrackingMode::MultiView,
            quality: if good_face_points >= 4 && error < 0.015 {
                TrackingQuality::Good
            } else {
                TrackingQuality::Degraded
            },
        });
        for (i, camera) in chosen.into_iter().enumerate() {
            let Some(camera) = camera else {
                continue;
            };
            let initial_origin = origin.or_else(|| {
                let nose = observations[i][7]?;
                Some(
                    camera.model.extrinsics.center().coords
                        + camera.model.pixel_ray_world(nose.pixel.x, nose.pixel.y)
                            * config.monocular_depth_m
                        - seed * Vec3::from(FACE[7]) * self.scale,
                )
            });
            let Some(initial_origin) = initial_origin else {
                continue;
            };
            if let Some(mut fit) = pnp(
                camera.model,
                &observations[i],
                self.scale,
                seed,
                initial_origin,
                config,
            ) && plausible(fit.rotation, chest)
            {
                if camera.needs_validation && (fit.origin - initial_origin).norm() > 0.15 {
                    continue;
                }
                fit.weight *= camera_weight(camera, time, config).min(2.0);
                if let Some(old) = &mut combined {
                    if old.rotation.angle_to(&fit.rotation) > 0.65 {
                        continue;
                    }
                    let fraction = fit.weight / (old.weight + fit.weight);
                    old.rotation = old.rotation.slerp(&fit.rotation, fraction);
                    old.weight += fit.weight;
                    old.time = old.time.max(fit.time);
                } else {
                    combined = Some(fit);
                }
            }
        }
        combined
    }
}

fn camera_weight(camera: &Camera, time: HostTime, config: &FusionConfig) -> f64 {
    camera.weight
        * camera.joined_at.map_or(0.05, |at| {
            (seconds(time, at) / config.camera_ramp_s).clamp(0.05, 1.0)
        })
}

fn plausible(rotation: Quat, chest: Option<Quat>) -> bool {
    if !rotation.coords.iter().all(|x| x.is_finite()) {
        return false;
    }
    chest.is_none_or(|chest| {
        let relative = chest.inverse() * rotation;
        let backward = relative * Vec3::z();
        let up = relative * Vec3::y();
        backward.x.atan2(backward.z).abs() < 110_f64.to_radians()
            && backward.y.abs() < 75_f64.to_radians().sin()
            && up.y > 60_f64.to_radians().cos()
    })
}

fn chest_rotation(joints: &[JointPose; JOINT_COUNT]) -> Option<Quat> {
    let p = |j: Joint| joints[j.index()].position;
    let left = p(Joint::LeftShoulder)?;
    let right = p(Joint::RightShoulder)?;
    let hips = (p(Joint::LeftHip)? + p(Joint::RightHip)?) * 0.5;
    basis(right - left, (left + right) * 0.5 - hips)
}
fn basis(right: Vec3, up: Vec3) -> Option<Quat> {
    let x = right.try_normalize(1e-6)?;
    let z = x.cross(&up).try_normalize(1e-6)?;
    let y = z.cross(&x);
    Some(Quat::from_rotation_matrix(
        &Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z])),
    ))
}
fn body_rotation(
    joints: &[JointPose; JOINT_COUNT],
    time: HostTime,
) -> Option<(Quat, HostTime, TrackingMode)> {
    let get = |j: Joint| {
        let p = joints[j.index()];
        if p.quality == TrackingQuality::Lost
            || matches!(p.mode, TrackingMode::Inferred | TrackingMode::Predicted)
            || !(0.0..=0.1).contains(&seconds(time, p.observation_time?))
        {
            return None;
        }
        Some((p.position?, p.observation_time?, p.mode))
    };
    let (left, right, canonical_mid) =
        if let (Some(l), Some(r)) = (get(Joint::LeftEar), get(Joint::RightEar)) {
            (l, r, Vec3::zeros())
        } else {
            (
                get(Joint::LeftEye)?,
                get(Joint::RightEye)?,
                Vec3::new(0.0, 0.008, -0.0725),
            )
        };
    let (l, lt, lm) = left;
    let (r, rt, rm) = right;
    let x = (r - l).try_normalize(1e-6)?;
    let (q, nt, nm) = if let Some((nose, at, mode)) = get(Joint::Nose) {
        let back = (l + r) * 0.5 - nose;
        let z = (back - x * back.dot(&x)).try_normalize(0.01)?;
        let y = z.cross(&x).try_normalize(1e-6)?;
        let reference_back = (canonical_mid - Vec3::from(FACE[9])).normalize();
        let reference = basis(Vec3::x(), reference_back.cross(&Vec3::x()))?;
        (basis(x, y)? * reference.inverse(), at, mode)
    } else {
        // Back views can retain the ear axis, but cannot observe head pitch.
        let up = chest_rotation(joints).map_or(Vec3::y(), |q| q * Vec3::y());
        (basis(x, up)?, lt.min(rt), lm)
    };
    plausible(q, chest_rotation(joints)).then_some((
        q,
        lt.min(rt).min(nt),
        if [lm, rm, nm].iter().all(|m| *m == TrackingMode::MultiView) {
            TrackingMode::MultiView
        } else {
            TrackingMode::Monocular
        },
    ))
}

fn rigid_fit(points: &[Option<Vec3>; 14], scale: f64) -> Option<(Quat, Vec3, f64, u8)> {
    let mut mask = points.map(|p| p.is_some());
    let mut result = None;
    for _ in 0..2 {
        let mut a = Vec3::zeros();
        let mut b = Vec3::zeros();
        let mut count = 0_u8;
        for i in 0..14 {
            if mask[i] {
                a += Vec3::from(FACE[i]) * scale;
                b += points[i]?;
                count += 1;
            }
        }
        if count < 4 {
            return None;
        }
        a /= f64::from(count);
        b /= f64::from(count);
        let mut h = Matrix3::zeros();
        for i in 0..14 {
            if mask[i] {
                h += (Vec3::from(FACE[i]) * scale - a) * (points[i]? - b).transpose();
            }
        }
        let svd = h.svd(true, true);
        if svd.singular_values[1] < 1e-5 {
            return None;
        }
        let u = svd.u?;
        let v = svd.v_t?.transpose();
        let mut correction = Matrix3::identity();
        correction[(2, 2)] = (v * u.transpose()).determinant().signum();
        let q = Quat::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
            v * correction * u.transpose(),
        ));
        let origin = b - q * a;
        let mut error = 0.0;
        for i in 0..14 {
            if mask[i] {
                let e = (origin + q * Vec3::from(FACE[i]) * scale - points[i]?).norm();
                error += e * e;
                if e > 0.035 {
                    mask[i] = false;
                }
            }
        }
        let rms = (error / f64::from(count)).sqrt();
        result = (rms < 0.035).then_some((q, origin, rms, count));
    }
    result
}

fn pnp(
    camera: CameraModel,
    observations: &[Option<JointEstimate2D>; 14],
    scale: f64,
    mut rotation: Quat,
    mut origin: Vec3,
    config: &FusionConfig,
) -> Option<Fit> {
    // A damped solve cannot establish rank from coincident or collinear pixels.
    let mut mean = Vector2::zeros();
    let mut count = 0.0;
    for observation in observations[..9].iter().flatten() {
        mean += observation.pixel;
        count += 1.0;
    }
    if count < 4.0 {
        return None;
    }
    mean /= count;
    let mut spread = nalgebra::Matrix2::zeros();
    for observation in observations[..9].iter().flatten() {
        let offset = observation.pixel - mean;
        spread += offset * offset.transpose() / count;
    }
    let trace = spread.trace();
    let difference =
        ((spread[(0, 0)] - spread[(1, 1)]).powi(2) + 4.0 * spread[(0, 1)].powi(2)).sqrt();
    if !trace.is_finite() || trace < 16.0 || (trace - difference) * 0.5 < 0.5 {
        return None;
    }
    let normalized =
        observations.map(|o| o.map(|o| camera.intrinsics.undistort_pixel(o.pixel.x, o.pixel.y)));
    let cr = camera.extrinsics.rotation.to_rotation_matrix();
    for _ in 0..10 {
        let mut h = SMatrix::<f64, 6, 6>::zeros();
        let mut g = SVector::<f64, 6>::zeros();
        for i in 0..14 {
            let (Some(obs), Some(pixel)) = (observations[i], normalized[i]) else {
                continue;
            };
            let local = rotation * Vec3::from(FACE[i]) * scale;
            let pc = camera
                .extrinsics
                .world_to_camera(&Point3::from(origin + local));
            if pc.z < 0.1 {
                return None;
            }
            let fx = camera.intrinsics.fx;
            let fy = camera.intrinsics.fy;
            let residual = Vector2::new((pc.x / pc.z - pixel.x) * fx, (pc.y / pc.z - pixel.y) * fy);
            let weight = obs.score * (config.huber_px / residual.norm().max(1e-9)).min(1.0);
            let projection = SMatrix::<f64, 2, 3>::new(
                fx / pc.z,
                0.0,
                -fx * pc.x / pc.z.powi(2),
                0.0,
                fy / pc.z,
                -fy * pc.y / pc.z.powi(2),
            ) * cr.matrix();
            let skew = Matrix3::new(
                0.0, -local.z, local.y, local.z, 0.0, -local.x, -local.y, local.x, 0.0,
            );
            let mut j = SMatrix::<f64, 2, 6>::zeros();
            j.fixed_view_mut::<2, 3>(0, 0)
                .copy_from(&(-projection * skew));
            j.fixed_view_mut::<2, 3>(0, 3).copy_from(&projection);
            h += j.transpose() * j * weight;
            g += j.transpose() * residual * weight;
        }
        for i in 0..6 {
            h[(i, i)] += 1e-4;
        }
        let delta = h.lu().solve(&g)?;
        if !delta.iter().all(|v| v.is_finite()) {
            return None;
        }
        let dr = Vec3::new(delta[0], delta[1], delta[2]);
        let dt = Vec3::new(delta[3], delta[4], delta[5]);
        rotation = Quat::from_scaled_axis(-dr.cap_magnitude(0.3)) * rotation;
        origin -= dt.cap_magnitude(0.5);
        if delta.norm() < 1e-5 {
            break;
        }
    }
    let direction = (camera.extrinsics.center().coords - origin).try_normalize(1e-6)?;
    let facing = (-(rotation * Vec3::z())).dot(&direction);
    if facing < 0.15 {
        return None;
    }
    let mut cost = 0.0;
    let mut count = 0;
    let mut face_inliers = 0;
    let mut weight = 0.0;
    let mut time = HostTime(i64::MIN);
    for i in 0..14 {
        let Some(obs) = observations[i] else {
            continue;
        };
        let px = camera.project(&Point3::from(
            origin + rotation * Vec3::from(FACE[i]) * scale,
        ))?;
        let error = (px - obs.pixel).norm();
        if error < config.reject_px {
            face_inliers += usize::from(i < 9);
            cost += error * error;
            weight += obs.score;
            count += 1;
            time = time.max(obs.observation_time);
        }
    }
    if face_inliers < 4 || count * 3 < observations.iter().flatten().count() * 2 {
        return None;
    }
    let rms = (cost / count as f64).sqrt();
    Some(Fit {
        rotation,
        origin,
        weight: weight * facing / (1.0 + rms * rms),
        time,
        mode: TrackingMode::Monocular,
        quality: TrackingQuality::Degraded,
    })
}

/// Fit face orientation in a single camera's world using the generic metric face.
/// Assumed intrinsics yield a low-confidence display estimate, never a calibration.
pub(crate) fn estimate_single_view(
    camera: CameraModel,
    observation: &mocap_core::Pose2DObservation,
    time: HostTime,
) -> Option<HeadEstimate> {
    let config = FusionConfig::default();
    let mut points = [None; 14];
    for p in &observation.details {
        if !p.point.is_face()
            || ![p.u, p.v, p.score].iter().all(|x| x.is_finite())
            || f64::from(p.score) < config.min_score
            || p.score > 1.0
            || p.u < 0.0
            || p.v < 0.0
            || p.u >= camera.intrinsics.size.width as f32
            || p.v >= camera.intrinsics.size.height as f32
        {
            continue;
        }
        let slot = &mut points[p.point.index() - 42];
        let candidate = JointEstimate2D {
            pixel: Vector2::new(f64::from(p.u), f64::from(p.v)),
            score: f64::from(p.score),
            observation_time: observation.received_at,
            time_uncertainty_s: 0.0,
            interpolated: false,
        };
        if slot.is_none_or(|old: JointEstimate2D| old.score < candidate.score) {
            *slot = Some(candidate);
        }
    }
    let nose = points[7].or(points[6])?;
    let frontal = camera.extrinsics.rotation.inverse()
        * Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::PI);
    let origin = camera.extrinsics.center().coords
        + camera.pixel_ray_world(nose.pixel.x, nose.pixel.y) * config.monocular_depth_m
        - frontal * Vec3::from(FACE[7]);
    let fit = pnp(camera, &points, 1.0, frontal, origin, &config)?;
    Some(HeadEstimate {
        rotation: fit.rotation,
        source: HeadSource::Face,
        quality: TrackingQuality::Degraded,
        mode: TrackingMode::Monocular,
        time,
        observation_age_s: time.secs_since(observation.received_at).max(0.0) as f32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{Distortion, Extrinsics, ImageSize, Intrinsics, Pose3, VrDevice};

    fn camera() -> CameraModel {
        let rotation = Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::PI);
        CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 720,
                },
                fx: 900.0,
                fy: 880.0,
                cx: 640.0,
                cy: 360.0,
                distortion: Distortion {
                    k1: -0.15,
                    k2: 0.03,
                    p1: 0.001,
                    p2: -0.002,
                    k3: 0.0,
                },
                revision: 1,
            },
            extrinsics: Extrinsics {
                rotation,
                translation: -(rotation * Vec3::new(0.0, 1.6, -3.0)),
            },
        }
    }
    #[test]
    fn distorted_pnp_recovers_yaw_pitch_roll_and_rejects_back_face() {
        let camera = camera();
        let expected = Quat::from_euler_angles(0.25, 0.7, -0.18);
        let origin = Vec3::new(0.2, 1.65, 0.1);
        let observations = std::array::from_fn(|i| {
            let pixel = camera
                .project(&Point3::from(origin + expected * Vec3::from(FACE[i])))
                .unwrap();
            Some(JointEstimate2D {
                pixel,
                score: 0.9,
                observation_time: HostTime(0),
                time_uncertainty_s: 0.0,
                interpolated: false,
            })
        });
        let fit = pnp(
            camera,
            &observations,
            1.0,
            Quat::identity(),
            origin + Vec3::new(0.1, 0.0, 0.3),
            &FusionConfig::default(),
        )
        .unwrap();
        assert!(fit.rotation.angle_to(&expected) < 1e-4);
        assert!((fit.origin - origin).norm() < 1e-4);
        let back = Quat::from_axis_angle(&Vec3::y_axis(), std::f64::consts::PI);
        let behind = std::array::from_fn(|i| {
            observations[i].map(|mut o| {
                o.pixel = camera
                    .project(&Point3::from(origin + back * Vec3::from(FACE[i])))
                    .unwrap();
                o
            })
        });
        assert!(pnp(camera, &behind, 1.0, back, origin, &FusionConfig::default()).is_none());
        let collapsed = observations.map(|o| {
            o.map(|mut o| {
                o.pixel = Vector2::new(640.0, 360.0);
                o
            })
        });
        assert!(
            pnp(
                camera,
                &collapsed,
                1.0,
                Quat::identity(),
                origin,
                &FusionConfig::default()
            )
            .is_none()
        );
    }
    #[test]
    fn rigid_fit_handles_missing_points_and_degenerate_points() {
        let q = Quat::from_euler_angles(-0.3, 0.8, 0.2);
        let origin = Vec3::new(0.2, 1.6, -0.2);
        let mut points = FACE.map(|p| Some(origin + q * Vec3::from(p)));
        points[0] = None;
        points[5] = None;
        let fit = rigid_fit(&points, 1.0).unwrap();
        assert!(fit.0.angle_to(&q) < 1e-6);
        assert!((fit.1 - origin).norm() < 1e-6);
        assert!(rigid_fit(&[Some(Vec3::zeros()); 14], 1.0).is_none());
    }
    #[test]
    fn vr_priority_freshness_and_bounded_hold() {
        let mut head = Head::default();
        let config = FusionConfig::default();
        let joints = crate::FusionOutput::default().joints;
        let q = Quat::from_euler_angles(0.2, 0.5, -0.1);
        let vr = [
            Some(VrPoseSample {
                device: VrDevice::Head,
                pose: Pose3 {
                    position: Vec3::zeros(),
                    rotation: q,
                },
                received_at: HostTime(0),
            }),
            None,
            None,
        ];
        let first = head
            .update(&[], &joints, &vr, HostTime(0), &config)
            .unwrap();
        assert_eq!(first.source, HeadSource::Vr);
        assert!(first.rotation.angle_to(&q) < 1e-9);
        let held = head
            .update(&[], &joints, &vr, HostTime(200_000_000), &config)
            .unwrap();
        assert_eq!(held.mode, TrackingMode::Predicted);
        assert_eq!(held.quality, TrackingQuality::Degraded);
        assert!(
            head.update(&[], &joints, &vr, HostTime(401_000_000), &config)
                .is_none()
        );
        // A future sample is not evidence at the requested time.
        let mut fresh = Head::default();
        assert!(
            fresh
                .update(&[], &joints, &vr, HostTime(-1), &config)
                .is_none()
        );
    }
    #[test]
    fn neck_gate_rejects_inversion_without_clamping_valid_motion() {
        assert!(plausible(
            Quat::from_euler_angles(0.2, 0.9, 0.2),
            Some(Quat::identity())
        ));
        assert!(!plausible(
            Quat::from_axis_angle(&Vec3::y_axis(), std::f64::consts::PI),
            Some(Quat::identity())
        ));
        assert!(!plausible(
            Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::PI),
            Some(Quat::identity())
        ));
    }

    #[test]
    fn body_fallback_respects_canonical_axes_and_is_degraded() {
        let mut joints = crate::FusionOutput::default().joints;
        let expected = Quat::from_euler_angles(0.2, 0.6, -0.1);
        let origin = Vec3::new(0.0, 1.6, 0.0);
        for (i, joint) in BODY.into_iter().enumerate() {
            let p = &mut joints[joint.index()];
            p.position = Some(origin + expected * Vec3::from(FACE[i + 9]));
            p.quality = TrackingQuality::Good;
            p.mode = TrackingMode::MultiView;
            p.observation_time = Some(HostTime(0));
        }
        let mut head = Head::default();
        let estimate = head
            .update(
                &[],
                &joints,
                &[None; 3],
                HostTime(0),
                &FusionConfig::default(),
            )
            .unwrap();
        assert_eq!(estimate.source, HeadSource::Body);
        assert_eq!(estimate.quality, TrackingQuality::Degraded);
        assert!(estimate.rotation.angle_to(&expected) < 1e-6);
        joints[Joint::Nose.index()].position = None;
        let back = Head::default()
            .update(
                &[],
                &joints,
                &[None; 3],
                HostTime(0),
                &FusionConfig::default(),
            )
            .unwrap();
        assert_eq!(back.source, HeadSource::Body);
        assert_eq!(back.quality, TrackingQuality::Degraded);
        let held = head
            .update(
                &[],
                &crate::FusionOutput::default().joints,
                &[None; 3],
                HostTime(200_000_000),
                &FusionConfig::default(),
            )
            .unwrap();
        assert_eq!(held.mode, TrackingMode::Predicted);
    }
}
