//! Coordinate-free placement hints, evaluated at most five times per second.
use mocap_body_fusion::{FusionConfig, FusionOutput, ObservationBuffer};
use mocap_core::*;
use serde::Serialize;
use std::{
    collections::BTreeMap,
    f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU},
};

const PERIOD_S: f64 = 0.2;
const APPEAR_S: f64 = 1.0;
const CLEAR_S: f64 = 2.0;
const MIN_ANGLE: f64 = 20.0 * PI / 180.0;
const ROLES: [TrackerRole; 6] = [
    TrackerRole::Hip,
    TrackerRole::Chest,
    TrackerRole::LeftKnee,
    TrackerRole::RightKnee,
    TrackerRole::LeftFoot,
    TrackerRole::RightFoot,
];

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
enum Code {
    NoView,
    SingleView,
    NarrowBaseline,
    SectorUncovered,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
enum Sector {
    Front,
    FrontRight,
    Right,
    BackRight,
    Back,
    BackLeft,
    Left,
    FrontLeft,
}

#[derive(Clone, PartialEq, Serialize)]
struct Hint {
    code: Code,
    joints: Vec<TrackerRole>,
    sector: Option<Sector>,
}

#[derive(Serialize)]
pub(super) struct Status {
    state: &'static str,
    hints: Vec<Hint>,
}
impl Default for Status {
    fn default() -> Self {
        Self {
            state: "unavailable",
            hints: Vec::new(),
        }
    }
}

#[derive(Default)]
struct Latch {
    present_since: Option<HostTime>,
    absent_since: Option<HostTime>,
    visible: bool,
}
type Key = (Code, TrackerRole, Option<Sector>);

#[derive(Default)]
pub(super) struct Assistance {
    observations: BTreeMap<CameraKey, ObservationBuffer>,
    latches: BTreeMap<Key, Latch>,
    last_update: Option<HostTime>,
    status: Status,
}
impl Assistance {
    pub fn observe(&mut self, observation: Pose2DObservation) {
        let buffer = self
            .observations
            .entry(observation.camera)
            .or_insert_with(|| {
                let mut config = FusionConfig::default().buffer;
                config.max_frames = 2;
                ObservationBuffer::new(config)
            });
        buffer.push(observation);
    }
    pub fn remove(&mut self, key: CameraKey) {
        self.observations.remove(&key);
    }
    pub fn status(&self) -> &Status {
        &self.status
    }

    pub fn update(
        &mut self,
        now: HostTime,
        output: &FusionOutput,
        cameras: impl IntoIterator<Item = (CameraKey, CameraModel)>,
    ) {
        if self
            .last_update
            .is_some_and(|t| now.secs_since(t) < PERIOD_S)
        {
            return;
        }
        self.last_update = Some(now);
        let cameras: Vec<_> = cameras.into_iter().collect();
        let facing = [TrackerRole::Hip, TrackerRole::Chest]
            .into_iter()
            .find_map(|role| {
                output
                    .trackers
                    .iter()
                    .find(|t| t.role == role && fresh_tracker(t))
                    .and_then(|t| {
                        let f = t.pose.rotation * -Vec3::z();
                        (f.iter().all(|v| v.is_finite()) && f.x.hypot(f.z) > 1e-6)
                            .then_some((t.pose.position, f.x.atan2(-f.z)))
                    })
            });
        let person_visible = cameras.iter().any(|(key, _)| {
            self.observations
                .get(key)
                .is_some_and(|b| Joint::ALL.into_iter().any(|j| good(b, now, j)))
        });
        let Some((center, yaw)) = facing.filter(|(p, _)| p.iter().all(|v| v.is_finite())) else {
            self.unavailable();
            return;
        };
        if cameras.is_empty() || !person_visible {
            self.unavailable();
            return;
        }

        let mut raw = BTreeMap::new();
        let mut lower = Vec::new();
        for role in ROLES {
            let position = joint_position(output, role);
            let rays: Vec<_> = cameras
                .iter()
                .filter(|(key, _)| {
                    self.observations
                        .get(key)
                        .is_some_and(|b| role_visible(b, now, role))
                })
                .map(|(_, c)| {
                    position.and_then(|p| (c.extrinsics.center().coords - p).try_normalize(1e-6))
                })
                .collect();
            let mut max_angle = 0.0_f64;
            for (i, a) in rays.iter().enumerate() {
                for b in &rays[..i] {
                    if let (Some(a), Some(b)) = (a, b) {
                        // Opposite collinear rays also give no triangulation baseline.
                        max_angle = max_angle.max(a.dot(b).abs().clamp(0.0, 1.0).acos());
                    }
                }
            }
            let code = match rays.len() {
                0 => Some(Code::NoView),
                1 => Some(Code::SingleView),
                _ if position.is_some() && max_angle < MIN_ANGLE => Some(Code::NarrowBaseline),
                _ => None,
            };
            if let Some(code) = code {
                raw.insert((code, role, None), ());
            }
            if role != TrackerRole::Hip
                && role != TrackerRole::Chest
                && (code.is_some() || position.is_none())
            {
                lower.push(role);
            }
        }
        if !lower.is_empty()
            && let Some(sector) = uncovered_sector(&cameras, center, yaw)
        {
            for role in lower {
                raw.insert((Code::SectorUncovered, role, Some(sector)), ());
            }
        }
        self.smooth(now, raw);
    }
    fn unavailable(&mut self) {
        self.status = Status::default();
        self.latches.clear();
    }
    fn smooth(&mut self, now: HostTime, raw: BTreeMap<Key, ()>) {
        for key in raw.keys() {
            self.latches.entry(*key).or_default();
        }
        self.latches.retain(|key, latch| {
            if raw.contains_key(key) {
                latch.absent_since = None;
                let since = *latch.present_since.get_or_insert(now);
                if now.secs_since(since) >= APPEAR_S {
                    latch.visible = true;
                }
                true
            } else {
                latch.present_since = None;
                let since = *latch.absent_since.get_or_insert(now);
                latch.visible && now.secs_since(since) < CLEAR_S
            }
        });
        let mut hints: Vec<Hint> = Vec::new();
        // Severity precedes the documented joint order, independently of enum order.
        for code in [
            Code::NoView,
            Code::SingleView,
            Code::NarrowBaseline,
            Code::SectorUncovered,
        ] {
            for role in ROLES {
                for ((c, r, sector), latch) in &self.latches {
                    if *c != code || *r != role || !latch.visible {
                        continue;
                    }
                    if let Some(hint) = hints
                        .iter_mut()
                        .find(|h| h.code == code && h.sector == *sector)
                    {
                        hint.joints.push(role);
                    } else {
                        hints.push(Hint {
                            code,
                            joints: vec![role],
                            sector: *sector,
                        });
                    }
                }
            }
        }
        hints.truncate(4);
        self.status = Status {
            state: if hints.is_empty() {
                "ok"
            } else {
                "insufficient"
            },
            hints,
        };
    }
}

fn fresh_tracker(t: &TrackerPose) -> bool {
    t.quality != TrackingQuality::Lost
        && t.rotation_quality != TrackingQuality::Lost
        && t.mode != TrackingMode::Predicted
        && t.observation_age_s.is_finite()
        && (0.0..=0.1).contains(&t.observation_age_s)
}
fn good(buffer: &ObservationBuffer, now: HostTime, joint: Joint) -> bool {
    // Reuse fusion's visibility, finite-value, clock uncertainty and score gates.
    buffer
        .estimate(now, joint, 0.0)
        .is_some_and(|e| e.score >= FusionConfig::default().min_score)
}
fn role_visible(buffer: &ObservationBuffer, now: HostTime, role: TrackerRole) -> bool {
    let g = |j| good(buffer, now, j);
    match role {
        TrackerRole::Hip => g(Joint::LeftHip) && g(Joint::RightHip),
        TrackerRole::Chest => g(Joint::LeftShoulder) && g(Joint::RightShoulder),
        TrackerRole::LeftKnee => g(Joint::LeftKnee),
        TrackerRole::RightKnee => g(Joint::RightKnee),
        TrackerRole::LeftFoot => {
            g(Joint::LeftHeel)
                && [Joint::LeftBigToe, Joint::LeftSmallToe, Joint::LeftFootTip]
                    .into_iter()
                    .any(g)
        }
        TrackerRole::RightFoot => {
            g(Joint::RightHeel)
                && [
                    Joint::RightBigToe,
                    Joint::RightSmallToe,
                    Joint::RightFootTip,
                ]
                .into_iter()
                .any(g)
        }
        _ => false,
    }
}
fn joint_position(output: &FusionOutput, role: TrackerRole) -> Option<Vec3> {
    let p = |j: Joint| {
        output.joints[j.index()]
            .position
            .filter(|p| p.iter().all(|v| v.is_finite()))
    };
    match role {
        TrackerRole::Hip => Some((p(Joint::LeftHip)? + p(Joint::RightHip)?) * 0.5),
        TrackerRole::Chest => Some((p(Joint::LeftShoulder)? + p(Joint::RightShoulder)?) * 0.5),
        TrackerRole::LeftKnee => p(Joint::LeftKnee),
        TrackerRole::RightKnee => p(Joint::RightKnee),
        TrackerRole::LeftFoot | TrackerRole::RightFoot => output
            .trackers
            .iter()
            .find(|t| t.role == role && t.quality != TrackingQuality::Lost)
            .map(|t| t.pose.position)
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .or_else(|| {
                p(if role == TrackerRole::LeftFoot {
                    Joint::LeftAnkle
                } else {
                    Joint::RightAnkle
                })
            }),
        _ => None,
    }
}
fn uncovered_sector(
    cameras: &[(CameraKey, CameraModel)],
    center: Vec3,
    yaw: f64,
) -> Option<Sector> {
    let mut azimuths: Vec<_> = cameras
        .iter()
        .filter_map(|(_, c)| {
            let d = c.extrinsics.center().coords - center;
            (d.iter().all(|v| v.is_finite()) && d.x.hypot(d.z) > 1e-6)
                .then_some((d.x.atan2(-d.z) - yaw).rem_euclid(TAU))
        })
        .collect();
    azimuths.sort_by(f64::total_cmp);
    let first = *azimuths.first()?;
    let mut largest = (0.0, first);
    for (i, start) in azimuths.iter().enumerate() {
        let end = azimuths.get(i + 1).copied().unwrap_or(first + TAU);
        if end - start > largest.0 {
            largest = (end - start, start + (end - start) * 0.5);
        }
    }
    if largest.0 <= FRAC_PI_2 {
        return None;
    }
    let sectors = [
        Sector::Front,
        Sector::FrontRight,
        Sector::Right,
        Sector::BackRight,
        Sector::Back,
        Sector::BackLeft,
        Sector::Left,
        Sector::FrontLeft,
    ];
    Some(sectors[((largest.1 + FRAC_PI_4 * 0.5).rem_euclid(TAU) / FRAC_PI_4).floor() as usize % 8])
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{Value, json};

    fn cameras(centers: &[[f64; 3]]) -> Vec<(CameraKey, CameraModel)> {
        centers
            .iter()
            .enumerate()
            .map(|(i, center)| {
                (
                    CameraKey {
                        device: DeviceId::LOCAL,
                        index: i as u32,
                    },
                    CameraModel {
                        intrinsics: Intrinsics {
                            size: ImageSize {
                                width: 100,
                                height: 100,
                            },
                            fx: 90.0,
                            fy: 90.0,
                            cx: 50.0,
                            cy: 50.0,
                            distortion: Distortion::default(),
                            revision: 1,
                        },
                        extrinsics: Extrinsics {
                            rotation: Quat::identity(),
                            translation: -Vec3::from(*center),
                        },
                    },
                )
            })
            .collect()
    }
    fn body() -> FusionOutput {
        let mut output = FusionOutput::default();
        for j in &mut output.joints {
            j.position = Some(Vec3::new(0.0, 0.5, 0.0));
            j.quality = TrackingQuality::Good;
            j.mode = TrackingMode::MultiView;
        }
        output.trackers.push(TrackerPose {
            role: TrackerRole::Hip,
            pose: Pose3 {
                position: Vec3::new(0.0, 1.0, 0.0),
                rotation: Quat::identity(),
            },
            quality: TrackingQuality::Good,
            rotation_quality: TrackingQuality::Good,
            mode: TrackingMode::MultiView,
            time: HostTime(0),
            observation_age_s: 0.0,
        });
        output
    }
    fn observation(camera: CameraKey, now: HostTime, feet: bool) -> Pose2DObservation {
        Pose2DObservation {
            details: Vec::new(),
            camera,
            epoch: CameraEpoch(1),
            sequence: now.0 as u64,
            model_id: "synthetic".into(),
            intrinsics_revision: 1,
            image_size: ImageSize {
                width: 100,
                height: 100,
            },
            frame_time: now,
            frame_time_uncertainty_ns: 1,
            timestamp_kind: TimestampKind::Driver,
            received_at: now,
            joints: Joint::ALL
                .into_iter()
                .filter(|j| feet || j.index() < Joint::LeftAnkle.index())
                .map(|joint| Observation2D {
                    joint,
                    u: 50.0,
                    v: 50.0,
                    score: 0.95,
                    visibility: Some(1.0),
                })
                .collect(),
        }
    }
    fn update(
        a: &mut Assistance,
        t: f64,
        output: &FusionOutput,
        cameras: &[(CameraKey, CameraModel)],
        feet: bool,
    ) -> Value {
        let now = HostTime::from_secs_f64(t);
        for (key, _) in cameras {
            a.observe(observation(*key, now, feet));
        }
        a.update(now, output, cameras.iter().copied());
        serde_json::to_value(a.status()).unwrap()
    }
    fn settle(cameras: &[(CameraKey, CameraModel)], feet: bool) -> Value {
        let mut a = Assistance::default();
        let output = body();
        let mut value = Value::Null;
        for i in 0..=6 {
            value = update(&mut a, 1.0 + i as f64 * 0.2, &output, cameras, feet);
        }
        value
    }
    fn hint<'a>(status: &'a Value, code: &str) -> &'a Value {
        status["hints"]
            .as_array()
            .unwrap()
            .iter()
            .find(|h| h["code"] == code)
            .unwrap()
    }
    #[test]
    fn cameras_in_front_report_unobserved_feet_in_back_sector_without_coordinates() {
        let cameras = cameras(&[[-1.5, 1.5, -3.0], [1.5, 1.5, -3.0]]);
        let value = settle(&cameras, false);
        assert_eq!(value["state"], "insufficient");
        assert_eq!(
            hint(&value, "SectorUncovered"),
            &json!({"code":"SectorUncovered",
            "joints":["LeftFoot","RightFoot"],"sector":"back"})
        );
        assert_eq!(
            hint(&value, "NoView")["joints"],
            json!(["LeftFoot", "RightFoot"])
        );
        assert_eq!(
            value.as_object().unwrap().keys().collect::<Vec<_>>(),
            vec!["hints", "state"]
        );
        for h in value["hints"].as_array().unwrap() {
            assert_eq!(
                h.as_object().unwrap().keys().collect::<Vec<_>>(),
                vec!["code", "joints", "sector"]
            );
            assert!(h["joints"].as_array().unwrap().iter().all(Value::is_string));
        }
        let serialized = value.to_string();
        for forbidden in [
            "position",
            "xyz",
            "translation",
            "rotation",
            "camera",
            "pixel",
        ] {
            assert!(!serialized.contains(forbidden));
        }
        // Adequately observed feet do not receive a sector warning just for a gap.
        assert!(
            settle(&cameras, true)["hints"]
                .as_array()
                .unwrap()
                .is_empty()
        );
    }
    #[test]
    fn colocated_cameras_have_narrow_baseline_and_one_camera_is_single_view() {
        let value = settle(&cameras(&[[0.0, 1.5, -3.0], [0.01, 1.5, -3.0]]), true);
        assert_eq!(
            hint(&value, "NarrowBaseline")["joints"],
            json!([
                "Hip",
                "Chest",
                "LeftKnee",
                "RightKnee",
                "LeftFoot",
                "RightFoot"
            ])
        );
        let value = settle(&cameras(&[[0.0, 1.5, -3.0]]), true);
        assert_eq!(
            hint(&value, "SingleView")["joints"],
            json!([
                "Hip",
                "Chest",
                "LeftKnee",
                "RightKnee",
                "LeftFoot",
                "RightFoot"
            ])
        );
        assert_eq!(hint(&value, "SingleView")["sector"], Value::Null);
    }
    #[test]
    fn no_calibration_no_person_and_stale_observations_are_unavailable() {
        assert_eq!(settle(&[], true), json!({"state":"unavailable","hints":[]}));
        let mut a = Assistance::default();
        let cameras = cameras(&[[0.0, 1.5, -3.0]]);
        let output = body();
        update(&mut a, 1.0, &output, &cameras, true);
        a.update(
            HostTime::from_secs_f64(1.3),
            &output,
            cameras.iter().copied(),
        );
        assert_eq!(
            serde_json::to_value(a.status()).unwrap(),
            json!({"state":"unavailable","hints":[]})
        );
        assert_eq!(
            update(&mut a, 1.6, &FusionOutput::default(), &cameras, true)["state"],
            "unavailable"
        );
        let mut empty = observation(cameras[0].0, HostTime::from_secs_f64(2.0), true);
        empty.joints.clear();
        a.remove(cameras[0].0);
        a.observe(empty);
        a.update(
            HostTime::from_secs_f64(2.0),
            &output,
            cameras.iter().copied(),
        );
        assert_eq!(a.status().state, "unavailable");
    }
    #[test]
    fn appearance_clear_hysteresis_rate_limit_and_unavailable_reset() {
        let mut a = Assistance::default();
        let output = body();
        let one = cameras(&[[0.0, 1.5, -3.0]]);
        let broad = cameras(&[
            [0.0, 1.5, -3.0],
            [3.0, 1.5, 0.0],
            [0.0, 1.5, 3.0],
            [-3.0, 1.5, 0.0],
        ]);
        for i in 0..5 {
            assert_eq!(
                update(&mut a, 1.0 + 0.2 * i as f64, &output, &one, true)["state"],
                "ok"
            );
        }
        assert_eq!(
            update(&mut a, 2.0, &output, &one, true)["state"],
            "insufficient"
        );
        // A brief recovery does not clear an established hint.
        assert_eq!(
            update(&mut a, 2.2, &output, &broad, true)["state"],
            "insufficient"
        );
        assert_eq!(
            update(&mut a, 2.4, &output, &one, true)["state"],
            "insufficient"
        );
        for i in 0..10 {
            assert_eq!(
                update(&mut a, 2.6 + 0.2 * i as f64, &output, &broad, true)["state"],
                "insufficient"
            );
        }
        assert_eq!(update(&mut a, 4.6, &output, &broad, true)["state"], "ok");
        let last = a.last_update;
        update(&mut a, 4.61, &output, &one, true);
        assert_eq!(a.last_update, last);
        a.update(HostTime::from_secs_f64(5.0), &output, []);
        assert!(a.latches.is_empty());
    }
    #[test]
    fn sectors_follow_body_yaw_and_bad_scores_visibility_and_time_are_not_views() {
        let cameras = cameras(&[[0.0, 1.5, -3.0]]);
        for (yaw, expected) in [
            (0.0, Sector::Back),
            (-FRAC_PI_2, Sector::Right),
            (FRAC_PI_2, Sector::Left),
        ] {
            let front = Quat::from_axis_angle(&Vec3::y_axis(), yaw) * -Vec3::z();
            assert!(
                uncovered_sector(&cameras, Vec3::zeros(), front.x.atan2(-front.z))
                    == Some(expected)
            );
        }
        let mut buffer = ObservationBuffer::new(FusionConfig::default().buffer);
        let now = HostTime::from_secs_f64(1.0);
        let mut obs = observation(cameras[0].0, now, true);
        obs.joints
            .iter_mut()
            .for_each(|o| o.visibility = Some(0.01));
        buffer.push(obs);
        assert!(!role_visible(&buffer, now, TrackerRole::Hip));
        assert!(!good(&buffer, HostTime::from_secs_f64(1.3), Joint::LeftHip));
    }
}
