//! Bounded automatic VR alignment collection; solving belongs to a control worker.
use crate::{Error, Result};
use mocap_calibration::auto_alignment::{AutoAlignHint, AutoAlignReport, AutoAlignment};
use mocap_core::*;
use serde_json::{Value, json};

pub(crate) struct Collection {
    pub generation: u64,
    alignment: AutoAlignment,
    last_camera: Option<HostTime>,
    last_vr: [Option<HostTime>; 3],
    pub progress: Value,
    last_progress: Option<HostTime>,
    failed: bool,
    started: HostTime,
}

impl Collection {
    pub fn new(generation: u64) -> Result<Self> {
        Ok(Self {
            generation,
            alignment: AutoAlignment::new(Default::default()).map_err(|_| Error::Stopped)?,
            last_camera: None,
            last_vr: [None; 3],
            progress: json!({"samples":0,"coverage":0.0,"hint":"CollectMore","ready":false}),
            last_progress: None,
            failed: false,
            started: HostClock::now(),
        })
    }
    pub fn camera(&mut self, time: HostTime, joints: &[(Joint, Point3, f32)]) {
        if self.failed
            || time < self.started
            || self.last_camera.is_some_and(|t| time.0 - t.0 < 33_000_000)
        {
            return;
        }
        if self.alignment.push_camera(time, joints).is_err() {
            self.failed = true;
            return;
        }
        self.last_camera = Some(time);
        self.update(time);
    }
    pub fn vr(&mut self, sample: &VrPoseSample) {
        let index = super::vr_index(sample.device);
        if self.failed
            || sample.received_at < self.started
            || self.last_vr[index].is_some_and(|t| sample.received_at.0 - t.0 < 11_000_000)
        {
            return;
        }
        if self.alignment.push_vr(sample).is_err() {
            self.failed = true;
            return;
        }
        self.last_vr[index] = Some(sample.received_at);
    }
    fn update(&mut self, time: HostTime) {
        if self.last_progress.is_some_and(|t| time.secs_since(t) < 0.5) {
            return;
        }
        self.last_progress = Some(time);
        let p = self.alignment.progress();
        let ready = p.hint == AutoAlignHint::Ready && p.duration_s >= 8.0;
        let coverage = (p.motion_principal_std_m[2] / 0.04)
            .min(1.0)
            .min(p.samples_used.iter().copied().min().unwrap_or(0) as f64 / 40.0)
            .min(p.duration_s / 8.0)
            .clamp(0.0, 1.0);
        self.progress = json!({"samples":p.samples_used.iter().sum::<usize>(),"coverage":coverage,"hint":format!("{:?}",p.hint),"ready":ready});
    }
    pub fn error(&self, now: HostTime) -> Option<&'static str> {
        if self.failed {
            Some("自動整列の収集上限または入力条件を満たしていません。収集をやり直してください")
        } else if now.secs_since(self.started) > 120.0 {
            Some("自動整列の収集が120秒で終了しました。頭と両手を動かして収集をやり直してください")
        } else {
            None
        }
    }
    pub fn solve(self) -> Result<AutoAlignReport> {
        if self.failed {
            return Err(Error::Invalid(
                "自動整列の収集上限または入力条件を満たしていません",
            ));
        }
        let report = self
            .alignment
            .solve()
            .map_err(|_| Error::Invalid("自動整列の標本数・動作または幾何が不足しています"))?;
        if !report.passed {
            return Err(Error::Invalid("自動整列の品質ゲートを満たしていません"));
        }
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Action, Engine};
    use super::*;
    use mocap_calibration::vr_alignment::RigidTransform;
    #[test]
    fn failed_or_expired_collection_leaves_collecting_and_can_restart() {
        for expired in [false, true] {
            let mut engine = Engine::new(crate::Config::default());
            engine.apply(Action::StartAutoAlignment).unwrap();
            let collection = engine.auto_collecting.as_mut().unwrap();
            let now = if expired {
                HostTime(collection.started.0 + 120_000_000_001)
            } else {
                let now = HostClock::now();
                collection.vr(&VrPoseSample {
                    device: VrDevice::Head,
                    received_at: now,
                    pose: Pose3 {
                        position: Vec3::new(f64::NAN, 0.0, 0.0),
                        rotation: Quat::identity(),
                    },
                });
                now
            };
            engine.check_auto_alignment(now);
            assert!(engine.auto_collecting.is_none());
            assert!(engine.alignment_invalid);
            assert!(engine.alignment_error.is_some());
            assert!(engine.alignment_transform().is_none());
            engine.apply(Action::CancelAlignment).unwrap();
            assert!(engine.alignment_error.is_none());
            engine.apply(Action::StartAutoAlignment).unwrap();
            assert!(engine.auto_collecting.is_some());
            assert!(!engine.alignment_invalid);
            assert!(engine.alignment_error.is_none());
        }
    }
    fn motion(t: f64) -> ([Vec3; 3], [Quat; 3]) {
        let center = Vec3::new(
            0.35 * (0.71 * t).sin(),
            1.6 + 0.12 * (1.13 * t).sin(),
            0.3 * (0.93 * t).sin(),
        );
        let points = [
            center,
            center
                + Vec3::new(
                    -0.42 + 0.15 * (1.7 * t).sin(),
                    -0.28 + 0.23 * (1.31 * t).sin(),
                    0.2 * (1.87 * t).sin(),
                ),
            center
                + Vec3::new(
                    0.42 + 0.15 * (1.43 * t).sin(),
                    -0.28 + 0.23 * (1.61 * t).sin(),
                    0.2 * (2.13 * t).sin(),
                ),
        ];
        let rotations = std::array::from_fn(|d| {
            let d = d as f64;
            Quat::from_euler_angles(
                0.6 * ((1.29 + 0.2 * d) * t + 0.3 * d).sin(),
                0.85 * ((0.97 + 0.3 * d) * t).sin(),
                0.5 * ((1.67 + 0.1 * d) * t + 0.6 * d).sin(),
            )
        });
        (points, rotations)
    }
    #[test]
    fn synthetic_motion_installs_only_passed_current_generation_and_cancel_preserves_valid() {
        let mut engine = Engine::new(crate::Config::default());
        engine.apply(Action::StartAutoAlignment).unwrap();
        let mut collection = engine.auto_collecting.take().unwrap();
        collection.started = HostTime(0);
        let truth = RigidTransform {
            rotation: Quat::from_euler_angles(0.02, 0.63, -0.01),
            translation: Vec3::new(0.6, 0.04, -0.4),
        };
        let offsets = [
            Vec3::new(0.025, -0.065, 0.075),
            Vec3::new(0.03, -0.02, 0.06),
            Vec3::new(-0.02, 0.035, 0.045),
        ];
        for i in 0..=1800 {
            let t = i as f64 / 90.0;
            let (points, rotations) = motion(t);
            for (d, device) in [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist]
                .into_iter()
                .enumerate()
            {
                collection.vr(&VrPoseSample {
                    device,
                    received_at: HostTime::from_secs_f64(t + 1.04),
                    pose: Pose3 {
                        position: truth.rotation * points[d] + truth.translation
                            - rotations[d] * offsets[d],
                        rotation: rotations[d],
                    },
                });
            }
        }
        for i in 0..570 {
            let t = 0.5 + i as f64 / 30.0;
            let (points, rotations) = motion(t);
            let shoulders = [
                points[0] + Vec3::new(-0.19, -0.28, 0.0),
                points[0] + Vec3::new(0.19, -0.28, 0.0),
            ];
            let elbows = std::array::from_fn::<_, 2, _>(|d| {
                (shoulders[d] + points[d + 1]) * 0.5 + Vec3::new(0.0, 0.0, 0.18)
            });
            let axis = truth.rotation.inverse() * rotations[0] * Vec3::new(0.085, 0.0, 0.0);
            let joints = [
                (Joint::LeftEar, points[0] - axis),
                (Joint::RightEar, points[0] + axis),
                (Joint::LeftShoulder, shoulders[0]),
                (Joint::RightShoulder, shoulders[1]),
                (Joint::LeftElbow, elbows[0]),
                (Joint::RightElbow, elbows[1]),
                (Joint::LeftWrist, points[1]),
                (Joint::RightWrist, points[2]),
            ]
            .map(|(j, p)| (j, Point3::from(p), 0.95));
            collection.camera(HostTime::from_secs_f64(t + 1.0), &joints);
        }
        assert!(collection.progress["samples"].as_u64().unwrap() > 400);
        let generation = collection.generation;
        let report = collection.solve().unwrap();
        assert!(report.world_to_vr.rotation.angle_to(&truth.rotation) < 0.01);
        let mut failed = report.clone();
        failed.passed = false;
        assert!(
            engine
                .apply(Action::CommitAutoAlignment(generation, Box::new(failed)))
                .is_err()
        );
        assert!(engine.alignment_transform().is_none());
        assert!(
            engine
                .apply(Action::CommitAutoAlignment(
                    generation + 1,
                    Box::new(report.clone())
                ))
                .is_err()
        );
        engine
            .apply(Action::CommitAutoAlignment(
                generation,
                Box::new(report.clone()),
            ))
            .unwrap();
        assert_eq!(engine.alignment_transform(), Some(report.world_to_vr));
        engine.apply(Action::StartAutoAlignment).unwrap();
        engine.apply(Action::CancelAlignment).unwrap();
        assert_eq!(engine.alignment_transform(), Some(report.world_to_vr));
        assert!(
            engine
                .apply(Action::CommitAutoAlignment(
                    generation,
                    Box::new(report.clone())
                ))
                .is_err()
        );
        engine.apply(Action::StartAutoAlignment).unwrap();
        let (tx, mut rx) = tokio::sync::oneshot::channel();
        engine.apply(Action::TakeAutoAlignment(tx)).unwrap();
        let pending = rx.try_recv().unwrap().unwrap().generation;
        engine
            .apply(Action::CameraLost(CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            }))
            .unwrap();
        assert!(
            engine
                .apply(Action::CommitAutoAlignment(pending, Box::new(report)))
                .is_err()
        );
        assert!(Collection::new(1).unwrap().solve().is_err());
    }
    #[test]
    fn floor_board_contacts_are_converted_before_fitting() {
        use super::super::{AlignmentPoint, AlignmentStart, Collection as ContactCollection};
        use std::collections::{BTreeMap, BTreeSet};
        let points = [
            [0.0, 0.0, 0.0],
            [0.4, 0.0, 0.0],
            [0.0, 0.3, 0.0],
            [0.4, 0.3, 0.0],
        ];
        let offset = Vec3::new(0.0, 0.0, 0.1);
        let translation = Vec3::new(0.5, 0.2, -0.3);
        let mut samples = BTreeMap::new();
        let input = AlignmentStart {
            tip_offset_m: offset.into(),
            points: points
                .into_iter()
                .enumerate()
                .map(|(n, board_xyz_m)| {
                    let id = n.to_string();
                    let world =
                        mocap_calibration::session::board_point_to_world(Point3::from(board_xyz_m));
                    samples.insert(
                        id.clone(),
                        vec![
                            Pose3 {
                                position: world.coords + translation - offset,
                                rotation: Quat::identity()
                            };
                            3
                        ],
                    );
                    AlignmentPoint { id, board_xyz_m }
                })
                .collect(),
            validation_point_ids: vec!["3".into()],
        };
        let report = super::super::fit_alignment(ContactCollection {
            generation: 1,
            input,
            samples,
            counts: BTreeMap::new(),
            seen: BTreeSet::new(),
        })
        .unwrap();
        assert!((report.world_to_vr.translation - translation).norm() < 1e-9);
        assert!(report.world_to_vr.rotation.angle() < 1e-9);
    }
    fn contact_input() -> super::super::AlignmentStart {
        use super::super::{AlignmentPoint, AlignmentStart};
        AlignmentStart {
            tip_offset_m: [0.0, 0.0, 0.1],
            points: [
                [0.0, 0.0, 0.0],
                [0.4, 0.0, 0.0],
                [0.0, 0.3, 0.0],
                [0.4, 0.3, 0.0],
            ]
            .into_iter()
            .enumerate()
            .map(|(i, board_xyz_m)| AlignmentPoint {
                id: format!("p{i}"),
                board_xyz_m,
            })
            .collect(),
            validation_point_ids: vec!["p3".into()],
        }
    }
    #[test]
    fn contact_progress_counts_hands_uses_estimator_minimum_and_survives_failed_finish() {
        use super::super::{Input, fit_alignment};
        let mut engine = Engine::new(crate::Config::default());
        engine
            .apply(Action::StartAlignment(contact_input()))
            .unwrap();
        let initial = engine.alignment_progress();
        assert_eq!(initial["ready"], false);
        assert_eq!(initial["points"][2]["board_xyz_m"], json!([0.0, 0.3, 0.0]));
        assert_eq!(initial["points"][3]["validation"], true);
        let minimum =
            mocap_calibration::vr_alignment::AlignmentConfig::default().min_samples_per_point;
        for point in 0..4 {
            for n in 0..minimum {
                let now = HostClock::now();
                // Both hands may legitimately share a receive timestamp.
                for device in [VrDevice::LeftWrist, VrDevice::RightWrist] {
                    engine.input(Input::Vr(
                        Some(crate::VrSource::VrchatOsc),
                        VrPoseSample {
                            device,
                            pose: Pose3::identity(),
                            received_at: now,
                        },
                    ));
                }
                let hand = if n == 0 {
                    VrDevice::LeftWrist
                } else {
                    VrDevice::RightWrist
                };
                engine
                    .apply(Action::SampleAlignment(format!("p{point}"), hand))
                    .unwrap();
                assert!(
                    engine
                        .apply(Action::SampleAlignment(format!("p{point}"), hand))
                        .is_err()
                );
                let progress = engine.alignment_progress();
                assert_eq!(progress["ready"], point == 3 && n + 1 == minimum);
            }
        }
        let progress = engine.alignment_progress();
        assert_eq!(progress["points"][0]["samples_left"], 1);
        assert_eq!(progress["points"][0]["samples_right"], minimum - 1);
        assert_eq!(engine.alignment_progress(), progress);
        let (tx, mut rx) = tokio::sync::oneshot::channel();
        engine.apply(Action::TakeAlignment(tx)).unwrap();
        assert!(fit_alignment(rx.try_recv().unwrap().unwrap()).is_err());
        assert!(engine.alignment_invalid);
        assert_eq!(engine.alignment_progress(), progress);
        assert_eq!(engine.alignment_progress(), progress);
        engine.apply(Action::CancelAlignment).unwrap();
        assert!(engine.alignment_progress().is_null());
        engine
            .apply(Action::StartAlignment(contact_input()))
            .unwrap();
        assert_eq!(engine.alignment_progress(), initial);
        engine.apply(Action::StartAutoAlignment).unwrap();
        assert!(engine.alignment_progress().get("points").is_none());
        assert_eq!(engine.alignment_progress()["samples"], 0);
    }
    #[test]
    fn contact_progress_accepts_distinct_hands_at_same_time_and_rejects_head_and_nonfinite_pose() {
        use super::super::Input;
        let mut engine = Engine::new(crate::Config::default());
        engine
            .apply(Action::StartAlignment(contact_input()))
            .unwrap();
        let now = HostClock::now();
        for device in [VrDevice::LeftWrist, VrDevice::RightWrist] {
            engine.input(Input::Vr(
                Some(crate::VrSource::VrchatOsc),
                VrPoseSample {
                    device,
                    pose: Pose3::identity(),
                    received_at: now,
                },
            ));
            engine
                .apply(Action::SampleAlignment("p0".into(), device))
                .unwrap();
        }
        let progress = engine.alignment_progress();
        assert_eq!(progress["points"][0]["samples_left"], 1);
        assert_eq!(progress["points"][0]["samples_right"], 1);
        assert!(
            engine
                .apply(Action::SampleAlignment("p0".into(), VrDevice::Head))
                .is_err()
        );
        engine.input(Input::Vr(
            Some(crate::VrSource::VrchatOsc),
            VrPoseSample {
                device: VrDevice::RightWrist,
                pose: Pose3 {
                    position: Vec3::new(f64::NAN, 0.0, 0.0),
                    rotation: Quat::identity(),
                },
                received_at: HostClock::now(),
            },
        ));
        assert!(
            engine
                .apply(Action::SampleAlignment("p0".into(), VrDevice::RightWrist))
                .is_err()
        );
        assert_eq!(engine.alignment_progress(), progress);
    }
}
