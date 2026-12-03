//! Ephemeral loopback snapshots, built only during active preview polling.
use super::*;
use mocap_body_fusion::FusionOutput;
use mocap_core::DETAIL_COUNT;

// Same graph as the canvas skeleton. Only real fused positions are depth anchors.
const BONES: &[(usize, usize)] = &[
    (0, 1),
    (0, 2),
    (1, 3),
    (2, 4),
    (3, 5),
    (4, 6),
    (5, 6),
    (5, 7),
    (7, 9),
    (6, 8),
    (8, 10),
    (5, 11),
    (6, 12),
    (11, 12),
    (11, 13),
    (13, 15),
    (12, 14),
    (14, 16),
    (15, 19),
    (19, 17),
    (17, 18),
    (18, 15),
    (15, 23),
    (16, 22),
    (22, 20),
    (20, 21),
    (21, 16),
    (16, 24),
];

#[derive(Default)]
pub(super) struct LiftState {
    source: Option<(CameraKey, HostTime)>,
    depths: BTreeMap<CameraKey, (HostTime, Intrinsics, f64)>,
    details: mocap_body_fusion::single_view::SingleViewDetails,
    detail_output: (
        Option<mocap_core::HeadEstimate>,
        [Option<mocap_core::HandEstimate>; 2],
    ),
}

struct LiftView {
    key: CameraKey,
    intrinsics: Intrinsics,
    model: Option<CameraModel>,
    points: [Option<Vec3>; JOINT_COUNT],
    count: usize,
    mean_score: f64,
}

impl LiftState {
    fn select(&mut self, views: &[&LiftView], now: HostTime) -> Option<CameraKey> {
        let best = views.iter().copied().max_by(|a, b| {
            a.count
                .cmp(&b.count)
                .then(a.mean_score.total_cmp(&b.mean_score))
                .then_with(|| b.key.cmp(&a.key))
        })?;
        if let Some((key, since)) = self.source
            && let Some(old) = views.iter().copied().find(|v| v.key == key)
        {
            let improved = best.count >= old.count + 2
                || best.count == old.count && best.mean_score > old.mean_score + 0.1;
            if now.secs_since(since) < 1.0 || !improved {
                return Some(key);
            }
        }
        if self.source.is_none_or(|(key, _)| key != best.key) {
            self.source = Some((best.key, now));
        }
        Some(best.key)
    }

    fn depth(&mut self, view: &LiftView, now: HostTime, height: f64) -> f64 {
        let target = body_depth(&view.points, height)
            .unwrap_or(FusionConfig::default().monocular_depth_m)
            .clamp(0.2, 20.0);
        let depth = self
            .depths
            .get(&view.key)
            .filter(|(time, k, _)| {
                *k == view.intrinsics && (0.0..=0.5).contains(&now.secs_since(*time))
            })
            .map_or(target, |(time, _, old)| {
                old + (target - old) * (1.0 - (-now.secs_since(*time) / 0.25).exp())
            });
        self.depths.insert(view.key, (now, view.intrinsics, depth));
        depth
    }
}

fn median(values: &mut [f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(f64::total_cmp);
    Some((values[(values.len() - 1) / 2] + values[values.len() / 2]) * 0.5)
}

fn midpoint(points: &[Option<Vec3>; JOINT_COUNT], a: usize, b: usize) -> Option<Vec3> {
    Some((points[a]? + points[b]?) * 0.5)
}

fn body_depth(points: &[Option<Vec3>; JOINT_COUNT], height: f64) -> Option<f64> {
    // Preview priors, as fractions of stature: shoulders, torso, hips, ears.
    let mut depths: Vec<_> = [
        (points[5], points[6], 0.23),
        (midpoint(points, 5, 6), midpoint(points, 11, 12), 0.288),
        (points[11], points[12], 0.16),
        (points[3], points[4], 0.09),
    ]
    .into_iter()
    .filter_map(|(a, b, ratio)| {
        let span = (a? - b?).norm();
        (span > 1e-4).then_some(height * ratio / span)
    })
    .collect();
    median(&mut depths)
}

fn drawable(obs: &Pose2DObservation, joint: Joint) -> Option<Observation2D> {
    let p = *obs.joint(joint)?;
    // scoreStyle in view3d.js draws every finite score in (0, 1].
    ([p.u, p.v, p.score].iter().all(|v| v.is_finite())
        && p.score > 0.0
        && p.score <= 1.0
        && p.u >= 0.0
        && p.v >= 0.0
        && f64::from(p.u) < f64::from(obs.image_size.width)
        && f64::from(p.v) < f64::from(obs.image_size.height))
    .then_some(p)
}

fn usable_intrinsics(k: Intrinsics, size: ImageSize) -> bool {
    k.size == size
        && size.width > 0
        && size.height > 0
        && size.width <= 32768
        && size.height <= 32768
        && [
            k.fx,
            k.fy,
            k.cx,
            k.cy,
            k.distortion.k1,
            k.distortion.k2,
            k.distortion.k3,
            k.distortion.p1,
            k.distortion.p2,
        ]
        .iter()
        .all(|v| v.is_finite())
        && k.fx > 0.0
        && k.fy > 0.0
}

fn assumed_intrinsics(size: ImageSize) -> Intrinsics {
    // Centred pixel-centre principal point, 60 degree horizontal FOV, square pixels.
    let focal = f64::from(size.width) / (2.0 * 30.0_f64.to_radians().tan());
    Intrinsics {
        size,
        fx: focal,
        fy: focal,
        cx: (f64::from(size.width) - 1.0) * 0.5,
        cy: (f64::from(size.height) - 1.0) * 0.5,
        distortion: Distortion::default(),
        revision: 0,
    }
}

fn nearest_depth(index: usize, model: CameraModel, output: &FusionOutput) -> Option<f64> {
    let mut queue = [0; JOINT_COUNT];
    let mut visited = [false; JOINT_COUNT];
    let (mut head, mut tail) = (0, 1);
    queue[0] = index;
    visited[index] = true;
    while head < tail {
        let i = queue[head];
        head += 1;
        if let Some(p) = output.joints[i].position.filter(|p| position(*p).is_some()) {
            let depth = model.extrinsics.world_to_camera(&Point3::from(p)).z;
            if depth.is_finite() && depth > 0.01 {
                return Some(depth);
            }
        }
        for &(a, b) in BONES {
            let next = if a == i {
                b
            } else if b == i {
                a
            } else {
                continue;
            };
            if !visited[next] {
                queue[tail] = next;
                tail += 1;
                visited[next] = true;
            }
        }
    }
    None
}

fn virtual_model(view: &LiftView, depth: f64, height: f64) -> CameraModel {
    let p = &view.points;
    let centre = midpoint(p, 11, 12)
        .or_else(|| midpoint(p, 5, 6))
        .unwrap_or_else(|| p.iter().flatten().copied().sum::<Vec3>() / view.count as f64);
    let floor_pixel = (15..JOINT_COUNT)
        .filter_map(|i| p[i].map(|q| q.y))
        .max_by(f64::total_cmp);
    let camera_y = floor_pixel.map(|y| y * depth).unwrap_or_else(|| {
        // Only place the floor; absent feet remain absent. Upright height priors.
        [
            (midpoint(p, 3, 4), 0.936),
            (p[0], 0.94),
            (midpoint(p, 5, 6), 0.818),
            (midpoint(p, 11, 12), 0.53),
        ]
        .into_iter()
        .find_map(|(q, ratio)| q.map(|q| ratio * height + q.y * depth))
        .unwrap_or(0.5 * height + centre.y * depth)
    });
    let rotation = Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::PI);
    let center = Vec3::new(centre.x * depth, camera_y, -depth);
    CameraModel {
        intrinsics: view.intrinsics,
        extrinsics: Extrinsics {
            rotation,
            translation: -(rotation * center),
        },
    }
}

fn camera_json(
    key: CameraKey,
    label: String,
    model: CameraModel,
    state: &str,
    weight: f32,
) -> Value {
    let k = model.intrinsics;
    let fov =
        |n: u32, c: f64, f: f64| ((c / f).atan() + ((f64::from(n) - c) / f).atan()).to_degrees();
    json!({"key":format!("{}:{}",key.device.0,key.index),"label":label,"state":state,"weight":weight,
        "position":position(model.extrinsics.center().coords),"rotation":rotation(model.extrinsics.rotation.inverse()),
        "fov_deg":[fov(k.size.width,k.cx,k.fx),fov(k.size.height,k.cy,k.fy)],"size":[k.size.width,k.size.height]})
}

fn same_world(a: &CalibrationProfile, b: &CalibrationProfile) -> bool {
    a.world == b.world
        && match a.world {
            CalibrationWorld::BoardFloor => true,
            CalibrationWorld::BodyFloor => a
                .body_anchored
                .as_ref()
                .zip(b.body_anchored.as_ref())
                .is_some_and(|(a, b)| a.space_id == b.space_id && a.height_m == b.height_m),
            CalibrationWorld::Vr => a
                .vr_anchored
                .as_ref()
                .zip(b.vr_anchored.as_ref())
                .is_some_and(|(a, b)| a.space_id == b.space_id && a.offsets_m == b.offsets_m),
        }
}

pub(crate) fn empty(demo: bool) -> Value {
    json!({"world":"none","demo":demo,"age_ms":null,"floor_y":null,
        "joints":Joint::ALL.map(|joint|json!({"name":format!("{joint:?}"),"position":null,
            "quality":"Lost","mode":"Predicted","views":0})),
        "trackers":[],"cameras":[],"vr":{"head":null,"left_wrist":null,"right_wrist":null},
        "head":null,"hands":{"left":null,"right":null},
        "views":[],"truth":null,"provisional":null})
}

fn position(value: Vec3) -> Option<[f64; 3]> {
    value
        .iter()
        .all(|x| x.is_finite())
        .then_some([value.x, value.y, value.z])
}

fn rotation(value: Quat) -> Option<[f64; 4]> {
    let q = value.quaternion();
    let norm = q.norm();
    (q.coords.iter().all(|x| x.is_finite()) && norm > 1e-12)
        .then(|| [q.i / norm, q.j / norm, q.k / norm, q.w / norm])
}

fn quality(value: TrackingQuality) -> &'static str {
    match value {
        TrackingQuality::Good => "High",
        TrackingQuality::Degraded => "Low",
        TrackingQuality::Lost => "Lost",
    }
}

fn detail_json(output: &FusionOutput, world: &str) -> (Value, Value) {
    // Fusion already maps VR evidence through the inverse alignment into its world.
    // Applying the alignment again here would disagree with joints and trackers.
    if matches!(world, "provisional" | "none") {
        return (Value::Null, json!({"left":null,"right":null}));
    }
    let head = output.head.and_then(|h| {
        let rotation = rotation(h.rotation)?;
        h.observation_age_s.is_finite().then(|| json!({"rotation":rotation,
            "source":format!("{:?}",h.source),"quality":quality(h.quality),
            "mode":format!("{:?}",h.mode),"age_ms":(f64::from(h.observation_age_s)*1000.0).max(0.0)}))
    });
    let hand = |side: mocap_core::HandSide| {
        output.hands[side.index()]
            .filter(|h| h.side == side)
            .map(|h| {
                json!({"points":h.points.map(|p|p.and_then(position)),
            "quality":quality(h.quality),"mode":format!("{:?}",h.mode)})
            })
    };
    (
        json!(head),
        json!({"left":hand(mocap_core::HandSide::Left),"right":hand(mocap_core::HandSide::Right)}),
    )
}

impl Engine {
    pub(super) fn camera_label(&self, key: CameraKey) -> String {
        if self.config.demo {
            format!("デモカメラ {}", key.index + 1)
        } else {
            format!("Camera {}", key.index)
        }
    }

    pub(super) fn record_preview_view(&mut self, obs: &Pose2DObservation) {
        // Retain one bounded frame per source, even before calibration is available.
        if self
            .preview_views
            .get(&obs.camera)
            .is_some_and(|old| old.received_at > obs.received_at)
        {
            return;
        }
        if !self.preview_views.contains_key(&obs.camera) && self.preview_views.len() >= 32 {
            self.preview_views
                .retain(|_, old| obs.received_at.secs_since(old.received_at) <= 2.0);
            if self.preview_views.len() >= 32 {
                return;
            }
        }
        let mut latest = obs.clone();
        latest.joints.truncate(JOINT_COUNT);
        latest.details.truncate(DETAIL_COUNT);
        self.preview_views.insert(obs.camera, latest);
    }

    pub(super) fn update_preview(
        &mut self,
        control: &Control,
        now: HostTime,
        output: &FusionOutput,
    ) {
        let requested = control.preview_requested.load(Ordering::Relaxed);
        if requested == 0 || now.0.saturating_sub((requested - 1) as i64) > 2_000_000_000 {
            self.preview_lift = LiftState::default();
            if self.preview_tick.is_some()
                && let Ok(mut slot) = control.preview.try_write()
            {
                *slot = None;
                self.preview_tick = None;
            }
            return;
        }
        if self
            .preview_tick
            .is_some_and(|t| now.secs_since(t) < 1.0 / 15.0)
        {
            return;
        }
        self.preview_tick = Some(now);
        let value = self.preview_snapshot(now, output);
        if let Ok(mut slot) = control.preview.try_write() {
            *slot = Some((now, value));
        }
    }

    fn preview_profile(&self, obs: &Pose2DObservation) -> Option<&CalibrationProfile> {
        let p = self.profiles.get(&obs.camera)?;
        (usable_intrinsics(p.intrinsics, obs.image_size)
            && position(p.extrinsics.center().coords).is_some()
            && rotation(p.extrinsics.rotation).is_some()
            && self
                .cameras
                .get(&obs.camera)
                .is_none_or(|c| c.epoch == obs.epoch && !c.stale)
            && self
                .configurations
                .get(&obs.camera)
                .is_none_or(|c| *c == p.configuration)
            && self.check_world(p, Some(obs.camera)).is_ok())
        .then_some(p)
    }

    fn provisional_joints(
        &mut self,
        now: HostTime,
        output: &FusionOutput,
        world: &mut &'static str,
        joints: &mut [Value],
        cameras: &mut Vec<Value>,
    ) -> Value {
        self.preview_lift.detail_output = (None, [None; 2]);
        let recent = |o: &&Pose2DObservation| (0.0..=0.5).contains(&now.secs_since(o.received_at));
        let reference = self
            .installed
            .iter()
            .find_map(|key| self.profiles.get(key))
            .or_else(|| {
                self.preview_views
                    .values()
                    .filter(recent)
                    .find_map(|o| self.preview_profile(o))
            });
        let mut views: Vec<_> = self
            .preview_views
            .values()
            .filter(recent)
            .filter_map(|obs| {
                let profile = self
                    .preview_profile(obs)
                    .filter(|p| reference.is_none_or(|r| same_world(r, p)));
                let intrinsics = profile
                    .map(|p| p.intrinsics)
                    .or_else(|| {
                        self.profiles
                            .get(&obs.camera)
                            .map(|p| p.intrinsics)
                            .filter(|k| usable_intrinsics(*k, obs.image_size))
                    })
                    .or_else(|| {
                        self.intrinsic_profiles
                            .get(&obs.camera)
                            .map(|p| p.intrinsics)
                            .filter(|k| usable_intrinsics(*k, obs.image_size))
                    })
                    .filter(|k| usable_intrinsics(*k, obs.image_size))
                    .unwrap_or_else(|| assumed_intrinsics(obs.image_size));
                if !usable_intrinsics(intrinsics, obs.image_size) {
                    return None;
                }
                let mut scores = Vec::new();
                let points = Joint::ALL.map(|joint| {
                    let p = drawable(obs, joint)?;
                    let xy = intrinsics.undistort_pixel(f64::from(p.u), f64::from(p.v));
                    let point = Vec3::new(xy.x, xy.y, 1.0);
                    position(point)?;
                    scores.push(f64::from(p.score));
                    Some(point)
                });
                (!scores.is_empty()).then(|| LiftView {
                    key: obs.camera,
                    intrinsics,
                    points,
                    count: scores.len(),
                    mean_score: scores.iter().sum::<f64>() / scores.len() as f64,
                    model: profile.map(|p| CameraModel {
                        intrinsics,
                        extrinsics: p.extrinsics,
                    }),
                })
            })
            .collect();
        if *world == "none"
            && views.iter().any(|v| v.model.is_some())
            && let Some(p) = reference
        {
            *world = match p.world {
                CalibrationWorld::Vr => "vr",
                CalibrationWorld::BodyFloor => "body_floor",
                CalibrationWorld::BoardFloor => "board_floor",
            };
        }
        views.sort_by(|a, b| {
            b.model
                .is_some()
                .cmp(&a.model.is_some())
                .then(b.count.cmp(&a.count))
                .then(b.mean_score.total_cmp(&a.mean_score))
                .then(a.key.cmp(&b.key))
        });
        self.preview_lift
            .depths
            .retain(|_, (t, _, _)| (0.0..=0.5).contains(&now.secs_since(*t)));
        if views.is_empty() {
            self.preview_lift.source = None;
            self.preview_lift.details = Default::default();
            return Value::Null;
        }
        let has_fused = output
            .joints
            .iter()
            .any(|j| j.position.and_then(position).is_some());
        let has_calibrated = views.iter().any(|v| v.model.is_some());
        let has_uncalibrated = views.iter().any(|v| v.model.is_none());
        // One source for a wholly planar skeleton, or for the uncalibrated part of a mixed preview.
        let eligible: Vec<_> = views
            .iter()
            .filter(|v| {
                if !has_fused && has_calibrated {
                    v.model.is_some()
                } else if has_fused && has_uncalibrated {
                    v.model.is_none()
                } else {
                    true
                }
            })
            .collect();
        let source = self.preview_lift.select(&eligible, now);
        let height = self
            .config
            .body_height_m
            .filter(|h| h.is_finite() && (0.5..=2.5).contains(h))
            .unwrap_or(1.70);
        let mut used = BTreeMap::<CameraKey, usize>::new();
        let mut uncalibrated = false;
        for view in &views {
            if (!has_fused || view.model.is_none()) && Some(view.key) != source {
                continue;
            }
            let depth = self.preview_lift.depth(view, now, height);
            let mut model = view
                .model
                .unwrap_or_else(|| virtual_model(view, depth, height));
            if view.model.is_none() && has_fused {
                // A display-only translation from shared evidence; no inferred camera extrinsics.
                let mut offsets = [Vec::new(), Vec::new(), Vec::new()];
                for (i, p) in view.points.iter().enumerate() {
                    if let Some((ray, anchor)) = p.zip(output.joints[i].position) {
                        let lifted = model
                            .extrinsics
                            .camera_to_world(&Point3::from(ray * depth))
                            .coords;
                        let delta = anchor - lifted;
                        if position(delta).is_some() {
                            for axis in 0..3 {
                                offsets[axis].push(delta[axis]);
                            }
                        }
                    }
                }
                let fallback = Vec3::new(0.0, self.floor_y.unwrap_or(0.0), 0.0);
                let delta =
                    Vec3::from_fn(|axis, _| median(&mut offsets[axis]).unwrap_or(fallback[axis]));
                model.extrinsics.translation -= model.extrinsics.rotation * delta;
            }
            let mut count = 0;
            for (i, ray) in view.points.iter().enumerate() {
                if output.joints[i].position.is_some() || !joints[i]["position"].is_null() {
                    continue;
                }
                let Some(ray) = ray else {
                    continue;
                };
                let z = view
                    .model
                    .and_then(|m| nearest_depth(i, m, output))
                    .unwrap_or(depth);
                let Some(point) = position(
                    model
                        .extrinsics
                        .camera_to_world(&Point3::from(ray * z))
                        .coords,
                ) else {
                    continue;
                };
                joints[i]["position"] = json!(point);
                joints[i]["quality"] = json!("Degraded");
                joints[i]["mode"] = json!("Provisional");
                joints[i]["views"] = json!(1);
                count += 1;
            }
            if count == 0 {
                continue;
            }
            used.insert(view.key, count);
            if view.model.is_none() {
                uncalibrated = true;
                if !has_fused {
                    *world = "provisional";
                    cameras.clear();
                }
            }
            if !has_fused
                && view.model.is_none()
                && let Some(obs) = self.preview_views.get(&view.key)
            {
                let mut lifted = FusionOutput::default().joints;
                for (i, joint) in lifted.iter_mut().enumerate() {
                    if let Some(ray) = view.points[i] {
                        joint.position = Some(
                            model
                                .extrinsics
                                .camera_to_world(&Point3::from(ray * depth))
                                .coords,
                        );
                        joint.quality = TrackingQuality::Degraded;
                        joint.mode = mocap_core::TrackingMode::Monocular;
                        joint.observation_time = Some(obs.received_at);
                    }
                }
                self.preview_lift.detail_output =
                    self.preview_lift.details.update(model, obs, &lifted, now);
            }
            if view.model.is_none() || !self.installed.contains(&view.key) {
                let camera = camera_json(
                    view.key,
                    self.camera_label(view.key),
                    model,
                    "Provisional",
                    0.0,
                );
                cameras.retain(|old| old["key"] != camera["key"]);
                cameras.push(camera);
            }
        }
        let Some((&camera, _)) = used.iter().max_by_key(|(_, count)| **count) else {
            return Value::Null;
        };
        let not_contributing = used.keys().any(|k| {
            !self.installed.contains(k)
                || self.registry.weight(*k, now) <= 0.0
                || self.cameras.get(k).is_some_and(|c| !c.locked)
        });
        json!({"joints":used.values().sum::<usize>(),"reason":if uncalibrated { "uncalibrated" }
            else if not_contributing { "not_contributing" } else { "fill" }, "camera":self.camera_label(camera)})
    }

    pub(super) fn preview_snapshot(&mut self, now: HostTime, output: &FusionOutput) -> Value {
        let mut world = if self.vr_world() {
            "vr"
        } else if self.installed.is_empty() {
            "none"
        } else if self.body_world() {
            "body_floor"
        } else {
            "board_floor"
        };
        let mut joints: Vec<_> = output
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| {
                json!({
                    "name":format!("{:?}",Joint::ALL[i]),"position":j.position.and_then(position),
                    "quality":quality(j.quality),"mode":format!("{:?}",j.mode),"views":j.views
                })
            })
            .collect();
        let trackers: Vec<_> = output
            .trackers
            .iter()
            .map(|t| {
                json!({"role":format!("{:?}",t.role),
            "position":position(t.pose.position),"rotation":rotation(t.pose.rotation),
            "quality":quality(t.quality),"rotation_quality":quality(t.rotation_quality)})
            })
            .collect();
        let mut cameras: Vec<_> = self.installed.iter().filter_map(|key| {
            let p = self.profiles.get(key)?;
            let k = p.intrinsics;
            let fov = |n: u32, c: f64, f: f64| ((c / f).atan() + ((f64::from(n) - c) / f).atan()).to_degrees();
            Some(json!({"key":format!("{}:{}",key.device.0,key.index),"label":self.camera_label(*key),
                "state":self.registry.get(*key).map(|e|format!("{:?}",e.state())),"weight":self.registry.weight(*key,now),
                "position":position(p.extrinsics.center().coords),"rotation":rotation(p.extrinsics.rotation.inverse()),
                "fov_deg":[fov(k.size.width,k.cx,k.fx),fov(k.size.height,k.cy,k.fy)],"size":[k.size.width,k.size.height]}))
        }).collect();
        let provisional =
            self.provisional_joints(now, output, &mut world, &mut joints, &mut cameras);
        let inverse = if world == "vr" {
            Some(RigidTransform {
                rotation: Quat::identity(),
                translation: Vec3::zeros(),
            })
        } else {
            (world != "provisional")
                .then(|| self.alignment_transform().map(|t| t.inverse()))
                .flatten()
        };
        let sample = |i: usize| {
            self.vr[i].zip(inverse).map(|(sample, t)| {
                let pose = transform_pose(t, sample.pose);
                json!({"position":position(pose.position),"rotation":rotation(pose.rotation),
                "age_ms":(now.secs_since(sample.received_at)*1000.0).max(0.0)})
            })
        };
        let views: Vec<_> = self.preview_views.iter().filter(|(_,o)|now.secs_since(o.received_at)<=2.0)
            .map(|(key,o)| {
                let keypoints = Joint::ALL.map(|joint|o.joint(joint).and_then(|p|
                    [p.u,p.v,p.score].iter().all(|v|v.is_finite()).then_some([p.u,p.v,p.score])));
                let details: Vec<_> = (0..DETAIL_COUNT).map(|i| o.details.iter().find(|p|p.point.index()==i)
                    .and_then(|p|[p.u,p.v,p.score].iter().all(|v|v.is_finite()).then_some([p.u,p.v,p.score]))).collect();
                json!({"key":format!("{}:{}",key.device.0,key.index),"label":self.camera_label(*key),
                    "size":[o.image_size.width,o.image_size.height],"age_ms":(now.secs_since(o.received_at)*1000.0).max(0.0),
                    "keypoints":keypoints,"details":details})
            }).collect();
        let truth = (self.config.demo && world != "provisional")
            .then(|| json!({"joints":crate::demo::truth(now).joints.map(position)}));
        let (head, hands) = if world == "provisional" {
            // A separate display result: never mutate the fused output or registered cameras.
            let details = FusionOutput {
                head: self.preview_lift.detail_output.0,
                hands: self.preview_lift.detail_output.1,
                ..FusionOutput::default()
            };
            detail_json(&details, "preview")
        } else {
            detail_json(output, world)
        };
        json!({"world":world,"demo":self.config.demo,"age_ms":0.0,
            "floor_y":match world { "board_floor"|"body_floor"|"provisional"=>Some(0.0), "vr"=>self.floor_y, _=>None },
            "joints":joints,"trackers":trackers,"cameras":cameras,"head":head,"hands":hands,
            "vr":{"head":sample(0),"left_wrist":sample(1),"right_wrist":sample(2)},"views":views,"truth":truth,"provisional":provisional})
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_synthetic_input::observe::Observer;

    fn control() -> Control {
        Control {
            commands: mpsc::sync_channel(1).0,
            input: mpsc::sync_channel(1).0,
            output: Arc::new(AtomicBool::new(true)),
            stop: Arc::new(AtomicBool::new(false)),
            ticks: Arc::new(AtomicU64::new(0)),
            snapshots: Arc::new(RwLock::new((Value::Null, Value::Null))),
            preview_requested: Arc::new(AtomicU64::new(0)),
            preview: Arc::new(RwLock::new(None)),
            device_tx: Default::default(),
        }
    }

    #[test]
    fn provisional_face_and_hands_use_assumed_camera_and_never_enter_fusion() {
        use mocap_synthetic_input::{motion::Motion, rig::VirtualCamera, skeleton::Skeleton};
        let mut errors = Vec::new();
        for t in [0.0, 0.7, 1.5, 2.1] {
            let now = HostTime::from_secs_f64(t);
            let truth = Motion::Stand.sample(&Skeleton::default(), t);
            let key = CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            };
            let r = Quat::from_axis_angle(&Vec3::z_axis(), std::f64::consts::PI);
            let camera = VirtualCamera {
                key,
                model: CameraModel {
                    intrinsics: assumed_intrinsics(ImageSize {
                        width: 1280,
                        height: 960,
                    }),
                    extrinsics: Extrinsics {
                        rotation: r,
                        translation: -(r * Vec3::new(0.0, 1.3, -3.0)),
                    },
                },
                stream: Default::default(),
            };
            let mut obs = Observer::new(9).observe(&camera, &truth, 1).observation;
            obs.received_at = now;
            let mut engine = Engine::new(Config::default());
            engine.input(Input::Observation(obs.clone()));
            let output = engine.fusion.step(now);
            let before = format!("{output:?}");
            let snapshot = engine.preview_snapshot(now, &output);
            assert_eq!(snapshot["world"], "provisional");
            assert_eq!(snapshot["head"]["source"], "Face");
            assert_eq!(snapshot["head"]["quality"], "Low");
            assert_eq!(snapshot["head"]["mode"], "Monocular");
            let q = snapshot["head"]["rotation"].as_array().expect("face PnP");
            let q = Quat::new_normalize(nalgebra::Quaternion::new(
                q[3].as_f64().unwrap(),
                q[0].as_f64().unwrap(),
                q[1].as_f64().unwrap(),
                q[2].as_f64().unwrap(),
            ));
            let error = q
                .angle_to(&truth.details.as_ref().unwrap().head.rotation)
                .to_degrees();
            errors.push(error);
            assert!(
                error < 10.0,
                "single-view head error {error} degrees at {t}s"
            );
            for (side, wrist) in [("left", Joint::LeftWrist), ("right", Joint::RightWrist)] {
                assert!(!snapshot["hands"][side].is_null());
                assert_eq!(snapshot["hands"][side]["quality"], "Low");
                assert_eq!(
                    snapshot["hands"][side]["points"][0],
                    snapshot["joints"][wrist.index()]["position"]
                );
            }
            assert_eq!(before, format!("{:?}", engine.fusion.step(now)));
            assert!(output.head.is_none());
            assert!(output.hands.iter().all(Option::is_none));
            assert!(engine.fusion.camera_stats(key).is_none());
            assert!(engine.profiles.is_empty());
            assert!(!snapshot["vr"]["head"].is_object());
            obs.details.clear();
            obs.received_at = now.add_secs(0.2);
            engine.input(Input::Observation(obs.clone()));
            let held = engine.preview_snapshot(now.add_secs(0.2), &output);
            assert!(held["head"].is_object());
            assert!(held["hands"]["left"].is_object());
            obs.received_at = now.add_secs(0.401);
            engine.input(Input::Observation(obs));
            let expired = engine.preview_snapshot(now.add_secs(0.401), &output);
            assert!(expired["head"].is_null());
            assert!(expired["hands"]["left"].is_null());
            assert!(expired["hands"]["right"].is_null());
        }
        eprintln!("synthetic provisional head errors (degrees): {errors:?}");
    }

    #[test]
    fn preview_is_demand_driven_throttled_and_expires() {
        let mut engine = Engine::new(Config::default());
        let control = control();
        let now = HostTime(10_000_000_000);
        let output = FusionOutput::default();
        engine.update_preview(&control, now, &output);
        assert!(control.preview.read().unwrap().is_none());
        assert!(engine.preview_tick.is_none());
        control
            .preview_requested
            .store(now.0 as u64 + 1, Ordering::Relaxed);
        engine.update_preview(&control, now, &output);
        assert_eq!(engine.preview_tick, Some(now));
        engine.update_preview(&control, now.add_secs(0.02), &output);
        assert_eq!(engine.preview_tick, Some(now));
        engine.update_preview(&control, now.add_secs(0.07), &output);
        assert_eq!(engine.preview_tick, Some(now.add_secs(0.07)));
        engine.update_preview(&control, now.add_secs(2.01), &output);
        assert!(control.preview.read().unwrap().is_none());
        assert!(engine.preview_tick.is_none());
    }

    #[test]
    fn uncalibrated_views_are_visible_and_expire_in_two_seconds() {
        let mut engine = Engine::new(Config::default());
        let camera = crate::demo::cameras().unwrap().remove(0);
        let now = HostClock::now();
        let mut obs = Observer::new(5)
            .observe(&camera, &crate::demo::truth(now), 1)
            .observation;
        obs.received_at = now;
        obs.joints[0].u = f32::NAN;
        obs.details = vec![
            mocap_core::DetailObservation2D {
                point: mocap_core::DetailPoint::NOSE_TIP,
                u: 100.,
                v: 120.,
                score: 0.8,
            },
            mocap_core::DetailObservation2D {
                point: mocap_core::DetailPoint::CHIN,
                u: f32::NAN,
                v: 140.,
                score: 0.8,
            },
        ];
        // No lifecycle or calibration is installed; the early-return path still records 2D.
        engine.input(Input::Observation(obs));
        let snapshot = engine.preview_snapshot(now, &FusionOutput::default());
        assert_eq!(snapshot["world"], "provisional");
        assert!(snapshot["head"].is_null());
        assert_eq!(snapshot["hands"], json!({"left":null,"right":null}));
        assert_eq!(
            snapshot["views"][0]["details"].as_array().unwrap().len(),
            51
        );
        assert_eq!(
            snapshot["views"][0]["details"][49],
            json!([100., 120., 0.8_f32])
        );
        assert!(snapshot["views"][0]["details"][50].is_null());
        assert!(snapshot["views"][0]["details"][0].is_null());
        assert_eq!(
            snapshot["views"][0]["keypoints"].as_array().unwrap().len(),
            25
        );
        assert!(snapshot["views"][0]["keypoints"][0].is_null());
        assert!(
            snapshot["views"][0]["keypoints"]
                .as_array()
                .unwrap()
                .iter()
                .any(|p| p.is_array())
        );
        assert_eq!(snapshot["cameras"][0]["state"], "Provisional");
        assert_eq!(snapshot["provisional"]["reason"], "uncalibrated");
        assert!(snapshot["truth"].is_null());
        assert!(
            engine.preview_snapshot(now.add_secs(2.01), &FusionOutput::default())["views"]
                .as_array()
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn fused_preview_uses_internal_world_and_finite_normalized_arrays() {
        let mut engine = Engine::new(Config {
            demo: true,
            ..Default::default()
        });
        let cameras = crate::demo::cameras().unwrap();
        for camera in &cameras {
            engine
                .apply(Action::CameraConfiguration(
                    crate::engine::calib::configuration(
                        camera.key,
                        camera.model.intrinsics.size,
                        "external",
                        true,
                    ),
                ))
                .unwrap();
            engine
                .apply(Action::CameraReady(
                    camera.key,
                    SessionId(1),
                    CameraEpoch(1),
                    ClockId(0),
                    true,
                ))
                .unwrap();
        }
        engine.apply(Action::DemoCalibrate).unwrap();
        let mut observer = Observer::new(3);
        let base = HostClock::now();
        let mut output = FusionOutput::default();
        for frame in 0..40 {
            let now = base.add_secs(f64::from(frame) / 30.0);
            for camera in &cameras {
                let mut obs = observer
                    .observe(camera, &crate::demo::truth(now), frame as u64)
                    .observation;
                obs.received_at = now;
                engine.input(Input::Observation(obs));
            }
            output = engine.fusion.step(now);
        }
        let now = base.add_secs(39.0 / 30.0);
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "vr");
        assert_eq!(snapshot["joints"].as_array().unwrap().len(), 25);
        assert!(
            output
                .joints
                .iter()
                .filter(|j| j.position.is_some())
                .count()
                >= 10
        );
        for (i, j) in output.joints.iter().enumerate() {
            assert_eq!(
                snapshot["joints"][i]["name"],
                format!("{:?}", Joint::ALL[i])
            );
            if j.position.is_some() {
                assert_eq!(
                    snapshot["joints"][i]["position"],
                    json!(j.position.and_then(position))
                );
            }
        }
        for camera in snapshot["cameras"].as_array().unwrap() {
            let q = camera["rotation"].as_array().unwrap();
            assert!(
                (q.iter().map(|v| v.as_f64().unwrap().powi(2)).sum::<f64>() - 1.0).abs() < 1e-10
            );
        }
        let q = cameras[0].model.extrinsics.rotation.inverse();
        let forward = q * Vec3::z();
        let toward = Vec3::new(0.0, 0.875, 0.0) - cameras[0].model.extrinsics.center().coords;
        let cosine = forward.dot(&toward.normalize());
        assert!(cosine > 0.999, "optical forward cosine: {cosine}");
        fn finite(value: &Value) {
            match value {
                Value::Number(n) => assert!(n.as_f64().unwrap().is_finite()),
                Value::Array(values) => values.iter().for_each(finite),
                Value::Object(values) => values.values().for_each(finite),
                _ => {}
            }
        }
        finite(&snapshot);
    }

    fn observation(
        key: CameraKey,
        now: HostTime,
        points: &[(Joint, f32, f32, f32)],
    ) -> Pose2DObservation {
        Pose2DObservation {
            details: Vec::new(),
            camera: key,
            epoch: CameraEpoch(1),
            sequence: 1,
            model_id: "synthetic".into(),
            intrinsics_revision: 0,
            image_size: ImageSize {
                width: 640,
                height: 480,
            },
            frame_time: now,
            received_at: now,
            frame_time_uncertainty_ns: 0,
            timestamp_kind: TimestampKind::Driver,
            joints: points
                .iter()
                .map(|&(joint, u, v, score)| Observation2D {
                    joint,
                    u,
                    v,
                    score,
                    visibility: None,
                })
                .collect(),
        }
    }

    fn upper_body(key: CameraKey, now: HostTime) -> Pose2DObservation {
        observation(
            key,
            now,
            &[
                (Joint::LeftShoulder, 260.0, 160.0, 0.9),
                (Joint::RightShoulder, 380.0, 160.0, 0.9),
                (Joint::LeftElbow, 230.0, 210.0, 0.1),
                (Joint::RightElbow, 410.0, 210.0, 0.01),
                (Joint::LeftWrist, 210.0, 260.0, 0.001),
                (Joint::RightWrist, 430.0, 260.0, 0.8),
            ],
        )
    }

    fn point(snapshot: &Value, i: usize) -> Vec3 {
        let a = snapshot["joints"][i]["position"].as_array().unwrap();
        Vec3::new(
            a[0].as_f64().unwrap(),
            a[1].as_f64().unwrap(),
            a[2].as_f64().unwrap(),
        )
    }

    #[test]
    fn uncalibrated_upper_body_lifts_at_body_scale_without_inventing_feet_or_fusion() {
        let mut engine = Engine::new(Config {
            body_height_m: Some(1.9),
            ..Default::default()
        });
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let now = HostTime(5_000_000_000);
        engine.input(Input::Observation(upper_body(key, now)));
        let output = engine.fusion.step(now);
        let before = format!("{output:?}");
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "provisional");
        assert_eq!(snapshot["provisional"]["joints"], 6);
        assert_eq!(snapshot["floor_y"], 0.0);
        let shoulder_width = (point(&snapshot, 5) - point(&snapshot, 6)).norm();
        assert!((shoulder_width - 1.9 * 0.23).abs() < 1.9 * 0.23 * 0.3);
        assert!((point(&snapshot, 5).y - 1.9 * 0.818).abs() < 1e-5);
        assert!(((point(&snapshot, 5) + point(&snapshot, 6)) * 0.5).x.abs() < 1e-8);
        for i in [5, 6, 7, 8, 9, 10] {
            assert_eq!(snapshot["joints"][i]["mode"], "Provisional");
            assert_eq!(snapshot["joints"][i]["quality"], "Degraded");
            assert_eq!(snapshot["joints"][i]["views"], 1);
            assert!(point(&snapshot, i).iter().all(|v| v.is_finite()));
            assert!(point(&snapshot, i).z.abs() < 1e-8);
        }
        for i in 11..JOINT_COUNT {
            assert!(snapshot["joints"][i]["position"].is_null());
            assert_eq!(snapshot["joints"][i]["quality"], "Lost");
        }
        assert_eq!(
            snapshot["trackers"].as_array().unwrap().len(),
            output.trackers.len()
        );
        assert!(
            output
                .trackers
                .iter()
                .all(|t| t.quality == TrackingQuality::Lost)
        );
        assert_eq!(before, format!("{output:?}"));
        assert_eq!(before, format!("{:?}", engine.fusion.step(now)));
        assert!(engine.fusion.camera_stats(key).is_none());
        let stale = engine.preview_snapshot(now.add_secs(0.501), &output);
        assert!(stale["provisional"].is_null());
        assert!(
            stale["joints"]
                .as_array()
                .unwrap()
                .iter()
                .all(|j| j["position"].is_null())
        );
        assert!(!stale["views"].as_array().unwrap().is_empty());
        assert!(
            engine.preview_snapshot(now.add_secs(2.01), &output)["views"]
                .as_array()
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn calibrated_zero_weight_lift_uses_connected_fused_depth_and_preserves_output() {
        let mut engine = Engine::new(Config::default());
        let camera = crate::demo::cameras().unwrap().remove(0);
        let mut profile = crate::tests::profile(&camera);
        profile.intrinsics = assumed_intrinsics(ImageSize {
            width: 640,
            height: 480,
        });
        profile.extrinsics = Extrinsics::identity();
        let model = CameraModel {
            intrinsics: profile.intrinsics,
            extrinsics: profile.extrinsics,
        };
        engine.profiles.insert(camera.key, profile);
        engine.installed.insert(camera.key);
        let now = HostTime(5_000_000_000);
        let obs = observation(
            camera.key,
            now,
            &[
                (Joint::LeftShoulder, 250.0, 80.0, 0.9),
                (Joint::RightShoulder, 390.0, 80.0, 0.9),
                (Joint::LeftHip, 280.0, 240.0, 0.1),
                (Joint::LeftKnee, 290.0, 320.0, 0.01),
                (Joint::LeftAnkle, 300.0, 420.0, 0.001),
            ],
        );
        engine.cameras.insert(
            camera.key,
            Camera {
                session: SessionId(1),
                epoch: CameraEpoch(1),
                clock: ClockId(0),
                locked: true,
                last: None,
                stale: false,
                uncertainty_ns: None,
            },
        );
        assert!(
            engine
                .fusion
                .set_camera_epoch(camera.key, model, 1.0, CameraEpoch(1))
        );
        assert!(engine.fusion.set_camera_weight(camera.key, 0.0));
        engine.input(Input::Observation(obs.clone()));
        let mut output = FusionOutput::default();
        output.joints[5].position = Some(Vec3::new(-0.3, -0.8, 3.2));
        output.joints[6].position = Some(Vec3::new(0.3, -0.8, 4.0));
        for i in [5, 6] {
            output.joints[i].quality = TrackingQuality::Good;
            output.joints[i].mode = TrackingMode::MultiView;
        }
        let before = format!("{output:?}");
        let fusion_before = format!("{:?}", engine.fusion.step(now));
        let counters_before = serde_json::to_value(engine.fusion.camera_stats(camera.key)).unwrap();
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "board_floor");
        assert_eq!(snapshot["provisional"]["reason"], "not_contributing");
        for i in [5, 6] {
            assert_eq!(
                snapshot["joints"][i]["position"],
                json!(position(output.joints[i].position.unwrap()))
            );
            assert_eq!(snapshot["joints"][i]["mode"], "MultiView");
        }
        for i in [11, 13, 15] {
            assert_eq!(snapshot["joints"][i]["mode"], "Provisional");
            let p = point(&snapshot, i);
            assert!((p.z - 3.2).abs() < 1e-8);
            let px = model.project(&Point3::from(p)).unwrap();
            let detected = obs.joint(Joint::ALL[i]).unwrap();
            assert!((px.x - f64::from(detected.u)).abs() < 1e-8);
            assert!((px.y - f64::from(detected.v)).abs() < 1e-8);
        }
        assert_eq!(before, format!("{output:?}"));
        assert_eq!(
            counters_before,
            serde_json::to_value(engine.fusion.camera_stats(camera.key)).unwrap()
        );
        assert_eq!(counters_before["accepted_frames"], 0);
        assert_eq!(fusion_before, format!("{:?}", engine.fusion.step(now)));
        assert!(snapshot["trackers"].as_array().unwrap().is_empty());
    }

    #[test]
    fn calibrated_without_fused_joints_stays_in_world_and_visible_ankles_define_virtual_floor() {
        let now = HostTime(5_000_000_000);
        let camera = crate::demo::cameras().unwrap().remove(0);
        let mut obs = upper_body(camera.key, now);
        let mut engine = Engine::new(Config::default());
        let mut profile = crate::tests::profile(&camera);
        profile.intrinsics = assumed_intrinsics(obs.image_size);
        let model = CameraModel {
            intrinsics: profile.intrinsics,
            extrinsics: profile.extrinsics,
        };
        engine.profiles.insert(camera.key, profile);
        engine.record_preview_view(&obs);
        let output = FusionOutput::default();
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "board_floor");
        assert_eq!(snapshot["provisional"]["reason"], "not_contributing");
        let expected_depth = model.intrinsics.fx * (1.7 * 0.23) / 120.0;
        for i in [5, 6, 7, 8, 9, 10] {
            assert!(
                (model
                    .extrinsics
                    .world_to_camera(&Point3::from(point(&snapshot, i)))
                    .z
                    - expected_depth)
                    .abs()
                    < 1e-8
            );
        }
        engine.profiles.clear();
        obs.joints.push(Observation2D {
            joint: Joint::LeftAnkle,
            u: 280.0,
            v: 450.0,
            score: 0.1,
            visibility: None,
        });
        obs.joints.push(Observation2D {
            joint: Joint::RightAnkle,
            u: 360.0,
            v: 430.0,
            score: 0.1,
            visibility: None,
        });
        engine.record_preview_view(&obs);
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "provisional");
        assert!(point(&snapshot, 15).y.abs() < 1e-8);
        assert!(point(&snapshot, 16).y > 0.0);
        assert!(snapshot["joints"][13]["position"].is_null());
        assert!(snapshot["joints"][17]["position"].is_null());
    }

    #[test]
    fn planar_source_is_sticky_and_never_merges_uncalibrated_views() {
        let mut engine = Engine::new(Config::default());
        let a = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let b = CameraKey { index: 1, ..a };
        let now = HostTime(5_000_000_000);
        let mut oa = upper_body(a, now);
        let mut ob = upper_body(b, now);
        oa.joints.iter_mut().for_each(|p| p.score = 0.9);
        ob.joints.iter_mut().for_each(|p| p.score = 0.8);
        let output = FusionOutput::default();
        engine.record_preview_view(&oa);
        engine.record_preview_view(&ob);
        assert_eq!(
            engine.preview_snapshot(now, &output)["provisional"]["camera"],
            "Camera 0"
        );
        ob.joints.push(Observation2D {
            joint: Joint::LeftHip,
            u: 280.0,
            v: 300.0,
            score: 0.9,
            visibility: None,
        });
        ob.joints.push(Observation2D {
            joint: Joint::RightHip,
            u: 360.0,
            v: 300.0,
            score: 0.9,
            visibility: None,
        });
        for t in [0.4, 0.8, 1.01] {
            oa.received_at = now.add_secs(t);
            ob.received_at = oa.received_at;
            engine.record_preview_view(&oa);
            engine.record_preview_view(&ob);
            let snapshot = engine.preview_snapshot(now.add_secs(t), &output);
            assert_eq!(
                snapshot["provisional"]["camera"],
                if t < 1.0 { "Camera 0" } else { "Camera 1" }
            );
            if t < 1.0 {
                assert!(snapshot["joints"][11]["position"].is_null());
            }
        }
        oa.received_at = now.add_secs(1.6);
        engine.record_preview_view(&oa);
        // An expired source yields immediately rather than retaining stale geometry for hysteresis.
        assert_eq!(
            engine.preview_snapshot(now.add_secs(1.6), &output)["provisional"]["camera"],
            "Camera 0"
        );
    }

    #[test]
    fn demo_before_calibration_has_provisional_3d_without_sendable_trackers() {
        let mut engine = Engine::new(Config {
            demo: true,
            ..Default::default()
        });
        let now = HostTime(1_000_000_000);
        for camera in crate::demo::cameras().unwrap() {
            let mut obs = Observer::new(5)
                .observe(&camera, &crate::demo::truth(now), 1)
                .observation;
            obs.received_at = now;
            engine.input(Input::Observation(obs));
        }
        let output = engine.fusion.step(now);
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "provisional");
        assert!(snapshot["provisional"]["joints"].as_u64().unwrap() >= 10);
        assert_eq!(
            snapshot["trackers"].as_array().unwrap().len(),
            output.trackers.len()
        );
        assert!(
            snapshot["trackers"]
                .as_array()
                .unwrap()
                .iter()
                .all(|t| t["quality"] == "Lost")
        );
        assert!(snapshot["truth"].is_null()); // Truth is in VR space, not the display plane.
        assert!(output.joints.iter().all(|j| j.position.is_none()));
        assert!(
            output
                .trackers
                .iter()
                .all(|t| t.quality == TrackingQuality::Lost)
        );
    }

    #[test]
    fn body_depth_filter_is_frame_rate_independent_and_rejects_bad_pixels() {
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let k = assumed_intrinsics(ImageSize {
            width: 640,
            height: 480,
        });
        let mut points = [None; JOINT_COUNT];
        points[5] = Some(Vec3::new(-0.1, 0.0, 1.0));
        points[6] = Some(Vec3::new(0.1, 0.0, 1.0));
        let mut view = LiftView {
            key,
            intrinsics: k,
            model: None,
            points,
            count: 2,
            mean_score: 0.9,
        };
        let run = |view: &mut LiftView, hz: usize| {
            view.points = points;
            let mut state = LiftState::default();
            state.depth(view, HostTime(0), 1.7);
            view.points[6].as_mut().unwrap().x = 0.2;
            let mut result = 0.0;
            for i in 1..=hz {
                result = state.depth(view, HostTime::from_secs_f64(i as f64 / hz as f64), 1.7);
            }
            result
        };
        assert!((run(&mut view, 15) - run(&mut view, 60)).abs() < 1e-10);
        let now = HostTime(0);
        for (u, v, score) in [
            (f32::NAN, 0.0, 0.9),
            (640.0, 0.0, 0.9),
            (0.0, -1.0, 0.9),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, f32::INFINITY),
            (0.0, 0.0, 1.1),
        ] {
            assert!(
                drawable(
                    &observation(key, now, &[(Joint::Nose, u, v, score)]),
                    Joint::Nose
                )
                .is_none()
            );
        }
        assert!(
            drawable(
                &observation(key, now, &[(Joint::Nose, 0.0, 0.0, f32::MIN_POSITIVE)]),
                Joint::Nose
            )
            .is_some()
        );
    }

    #[test]
    fn board_preview_inverse_maps_vr_and_keeps_tracker_world_pose() {
        let mut engine = Engine::new(Config::default());
        let camera = crate::demo::cameras().unwrap().remove(0);
        let key = camera.key;
        engine.profiles.insert(key, crate::tests::profile(&camera));
        engine.installed.insert(key);
        let transform = RigidTransform {
            rotation: Quat::from_euler_angles(0.2, 0.6, -0.1),
            translation: Vec3::new(3.0, 1.0, 2.0),
        };
        let now = HostClock::now();
        let pose = Pose3 {
            position: Vec3::new(0.2, 1.3, -0.4),
            rotation: Quat::from_euler_angles(0.1, 0.3, 0.2),
        };
        engine.vr[0] = Some(VrPoseSample {
            device: VrDevice::Head,
            pose: transform_pose(transform, pose),
            received_at: now,
        });
        assert!(engine.preview_snapshot(now, &FusionOutput::default())["vr"]["head"].is_null());
        engine.alignment = Some(AlignmentReport {
            vr_source: Default::default(),
            world_to_vr: transform,
            tip: ControllerTip {
                offset_m: Vec3::zeros(),
                offset_uncertainty_m: 0.0,
            },
            contacts: vec![],
            fit_residuals_m: vec![],
            validation_residuals_m: vec![],
            passed: true,
        });
        let mut output = FusionOutput::default();
        output.trackers.push(TrackerPose {
            role: TrackerRole::Hip,
            pose,
            quality: TrackingQuality::Good,
            rotation_quality: TrackingQuality::Good,
            mode: TrackingMode::MultiView,
            time: now,
            observation_age_s: 0.0,
        });
        // Fusion receives inverse-aligned VR evidence, so its details already share the board world.
        output.head = Some(mocap_core::HeadEstimate {
            rotation: pose.rotation,
            source: mocap_core::HeadSource::Vr,
            quality: TrackingQuality::Good,
            mode: TrackingMode::MultiView,
            time: now,
            observation_age_s: 0.025,
        });
        let mut points = [None; 21];
        points[0] = Some(pose.position);
        points[20] = Some(Vec3::new(f64::NAN, 0., 0.));
        output.hands[0] = Some(mocap_core::HandEstimate {
            side: mocap_core::HandSide::Left,
            points,
            quality: TrackingQuality::Degraded,
            mode: TrackingMode::Monocular,
            time: now,
            observation_age_s: 0.,
        });
        let snapshot = engine.preview_snapshot(now, &output);
        assert_eq!(snapshot["world"], "board_floor");
        assert_eq!(snapshot["head"]["rotation"], json!(rotation(pose.rotation)));
        assert_eq!(snapshot["head"]["source"], "Vr");
        assert_eq!(snapshot["head"]["quality"], "High");
        assert!((snapshot["head"]["age_ms"].as_f64().unwrap() - 25.).abs() < 1e-5);
        assert_eq!(
            snapshot["hands"]["left"]["points"]
                .as_array()
                .unwrap()
                .len(),
            21
        );
        assert_eq!(
            snapshot["hands"]["left"]["points"][0],
            json!(position(pose.position))
        );
        assert!(snapshot["hands"]["left"]["points"][1].is_null());
        assert!(snapshot["hands"]["left"]["points"][20].is_null());
        assert!(snapshot["hands"]["right"].is_null());
        for world in ["vr", "body_floor"] {
            let (head, hands) = detail_json(&output, world);
            assert_eq!(head, snapshot["head"]);
            assert_eq!(hands, snapshot["hands"]);
        }
        let (head, hands) = detail_json(&output, "provisional");
        assert!(head.is_null());
        assert_eq!(hands, json!({"left":null,"right":null}));
        assert_eq!(
            snapshot["trackers"][0]["position"],
            json!(position(pose.position))
        );
        assert_eq!(
            snapshot["trackers"][0]["rotation"],
            json!(rotation(pose.rotation))
        );
        for axis in 0..3 {
            assert!(
                (snapshot["vr"]["head"]["position"][axis].as_f64().unwrap() - pose.position[axis])
                    .abs()
                    < 1e-10
            );
        }
    }
}
