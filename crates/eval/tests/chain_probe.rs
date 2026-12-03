use mocap_body_fusion::{BodyFusion, FusionConfig};
use mocap_core::{HostTime, Joint, Point3};
use mocap_synthetic_input::observe::Observer;

#[test]
fn simultaneous_fixture_geometry() {
    let s = mocap_eval::scenario("standing-4").expect("fixture");
    let truth = s.motion.sample(&s.skeleton, 0.0);
    let mut fusion = BodyFusion::new(FusionConfig::default());
    for c in &s.cameras {
        let p = Point3::from(truth.joints[Joint::LeftHip.index()]);
        let pixel = c.model.project(&p).expect("projection");
        let ray = c.model.pixel_ray_world(pixel.x, pixel.y);
        assert!((ray - (p - c.model.extrinsics.center()).normalize()).norm() < 1e-8);
        assert!(fusion.set_camera(c.key, c.model, 1.0));
        let mut observer = Observer::new(1);
        assert!(fusion.push_observation(observer.observe(c, &truth, 0).observation));
    }
    let output = fusion.step(HostTime::from_secs_f64(0.02));
    for joint in [
        Joint::LeftHip,
        Joint::RightHip,
        Joint::LeftAnkle,
        Joint::RightAnkle,
    ] {
        let p = &output.joints[joint.index()];
        assert!((p.position.expect("triangulated") - truth.joints[joint.index()]).norm() < 0.01);
        assert_eq!(p.views, 4);
        assert_eq!(p.quality, mocap_core::TrackingQuality::Good);
    }
}

#[test]
fn fixed_foot_attachment_matches_ground_truth_geometry() {
    for name in ["foot-lift-4", "walking-4", "turning-4", "jump-4"] {
        let s = mocap_eval::scenario(name).expect("fixture");
        for at in [0.0, 2.2, 2.6, 3.2, 5.0] {
            let truth = s.motion.sample(&s.skeleton, at);
            for (i, ids) in [
                [
                    Joint::LeftHeel,
                    Joint::LeftBigToe,
                    Joint::LeftSmallToe,
                    Joint::LeftFootTip,
                ],
                [
                    Joint::RightHeel,
                    Joint::RightBigToe,
                    Joint::RightSmallToe,
                    Joint::RightFootTip,
                ],
            ]
            .into_iter()
            .enumerate()
            {
                let toes = (truth.joints[ids[1].index()]
                    + truth.joints[ids[2].index()]
                    + truth.joints[ids[3].index()])
                    / 3.0;
                let centroid = (truth.joints[ids[0].index()] + toes) * 0.5;
                let foot = truth.trackers[i + 1].pose;
                let attachment = foot.position
                    + foot.rotation
                        * (mocap_core::Vec3::new(0.0, -0.04, -0.03) * s.skeleton.height_m);
                assert!((centroid - attachment).norm() < 1e-12);
            }
        }
    }
}

#[test]
fn monocular_floor_initialization_and_vr_height_are_depth_priors() {
    let mut s = mocap_eval::scenario("monocular").expect("fixture");
    s.cameras[0].stream.pixel_noise_std = 0.0;
    let camera = &s.cameras[0];
    let truth = s.motion.sample(&s.skeleton, 0.0);
    for vr in [false, true] {
        let config = FusionConfig::default();
        let mut fusion = BodyFusion::new(config.clone());
        fusion.set_camera(camera.key, camera.model, 1.0);
        if vr {
            fusion.push_vr(mocap_core::VrPoseSample {
                device: mocap_core::VrDevice::Head,
                pose: mocap_core::Pose3 {
                    position: truth.joints[Joint::Nose.index()] - config.head_joint_offset,
                    rotation: mocap_core::Quat::identity(),
                },
                received_at: HostTime(0),
            });
        }
        let mut observer = Observer::new(1);
        fusion.push_observation(observer.observe(camera, &truth, 0).observation);
        let mut output = fusion.step(HostTime::from_secs_f64(0.02));
        assert_eq!(
            output.trackers[0].quality,
            mocap_core::TrackingQuality::Lost
        );
        for frame in 1..=20 {
            let time = frame as f64 / 60.0;
            let truth = s.motion.sample(&s.skeleton, time);
            fusion.push_observation(observer.observe(camera, &truth, frame).observation);
            output = fusion.step(HostTime::from_secs_f64(time + 0.02));
        }
        let hip = output.trackers[0];
        assert_eq!(hip.quality, mocap_core::TrackingQuality::Degraded);
        assert_eq!(hip.mode, mocap_core::TrackingMode::Monocular);
        assert!(
            (hip.pose.position - truth.trackers[0].pose.position).norm() < 0.15,
            "{vr}: {:?}",
            hip.pose.position
        );
    }
}
