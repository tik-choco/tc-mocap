use crate::{VmcError, coords};
use mocap_body_fusion::JointPose;
use mocap_core::{
    HandEstimate, HandSide, HeadEstimate, HeadSource, JOINT_COUNT, Joint, Mat3, Pose3, Quat,
    TrackingMode, TrackingQuality, Vec3,
};
use nalgebra::{Quaternion, Rotation3};

/// Supported Unity HumanBodyBones, in parent-before-child wire order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(usize)]
pub enum Bone {
    Hips,
    Spine,
    Chest,
    UpperChest,
    Neck,
    Head,
    LeftUpperArm,
    LeftLowerArm,
    LeftHand,
    RightUpperArm,
    RightLowerArm,
    RightHand,
    LeftUpperLeg,
    LeftLowerLeg,
    LeftFoot,
    RightUpperLeg,
    RightLowerLeg,
    RightFoot,
    LeftThumbProximal,
    LeftThumbIntermediate,
    LeftThumbDistal,
    LeftIndexProximal,
    LeftIndexIntermediate,
    LeftIndexDistal,
    LeftMiddleProximal,
    LeftMiddleIntermediate,
    LeftMiddleDistal,
    LeftRingProximal,
    LeftRingIntermediate,
    LeftRingDistal,
    LeftLittleProximal,
    LeftLittleIntermediate,
    LeftLittleDistal,
    RightThumbProximal,
    RightThumbIntermediate,
    RightThumbDistal,
    RightIndexProximal,
    RightIndexIntermediate,
    RightIndexDistal,
    RightMiddleProximal,
    RightMiddleIntermediate,
    RightMiddleDistal,
    RightRingProximal,
    RightRingIntermediate,
    RightRingDistal,
    RightLittleProximal,
    RightLittleIntermediate,
    RightLittleDistal,
}

impl Bone {
    /// Hand side and zero-based finger/segment for the 30 finger bones.
    pub fn finger(self) -> Option<(HandSide, usize, usize)> {
        let i = (self as usize).checked_sub(18)?;
        Some((
            if i < 15 {
                HandSide::Left
            } else {
                HandSide::Right
            },
            i % 15 / 3,
            i % 3,
        ))
    }

    pub const ALL: [Self; 48] = [
        Self::Hips,
        Self::Spine,
        Self::Chest,
        Self::UpperChest,
        Self::Neck,
        Self::Head,
        Self::LeftUpperArm,
        Self::LeftLowerArm,
        Self::LeftHand,
        Self::RightUpperArm,
        Self::RightLowerArm,
        Self::RightHand,
        Self::LeftUpperLeg,
        Self::LeftLowerLeg,
        Self::LeftFoot,
        Self::RightUpperLeg,
        Self::RightLowerLeg,
        Self::RightFoot,
        Self::LeftThumbProximal,
        Self::LeftThumbIntermediate,
        Self::LeftThumbDistal,
        Self::LeftIndexProximal,
        Self::LeftIndexIntermediate,
        Self::LeftIndexDistal,
        Self::LeftMiddleProximal,
        Self::LeftMiddleIntermediate,
        Self::LeftMiddleDistal,
        Self::LeftRingProximal,
        Self::LeftRingIntermediate,
        Self::LeftRingDistal,
        Self::LeftLittleProximal,
        Self::LeftLittleIntermediate,
        Self::LeftLittleDistal,
        Self::RightThumbProximal,
        Self::RightThumbIntermediate,
        Self::RightThumbDistal,
        Self::RightIndexProximal,
        Self::RightIndexIntermediate,
        Self::RightIndexDistal,
        Self::RightMiddleProximal,
        Self::RightMiddleIntermediate,
        Self::RightMiddleDistal,
        Self::RightRingProximal,
        Self::RightRingIntermediate,
        Self::RightRingDistal,
        Self::RightLittleProximal,
        Self::RightLittleIntermediate,
        Self::RightLittleDistal,
    ];

    /// Exact protocol name (case-sensitive).
    pub fn name(self) -> &'static str {
        match self {
            Self::Hips => "Hips",
            Self::Spine => "Spine",
            Self::Chest => "Chest",
            Self::UpperChest => "UpperChest",
            Self::Neck => "Neck",
            Self::Head => "Head",
            Self::LeftUpperArm => "LeftUpperArm",
            Self::LeftLowerArm => "LeftLowerArm",
            Self::LeftHand => "LeftHand",
            Self::RightUpperArm => "RightUpperArm",
            Self::RightLowerArm => "RightLowerArm",
            Self::RightHand => "RightHand",
            Self::LeftUpperLeg => "LeftUpperLeg",
            Self::LeftLowerLeg => "LeftLowerLeg",
            Self::LeftFoot => "LeftFoot",
            Self::RightUpperLeg => "RightUpperLeg",
            Self::RightLowerLeg => "RightLowerLeg",
            Self::RightFoot => "RightFoot",
            Self::LeftThumbProximal => "LeftThumbProximal",
            Self::LeftThumbIntermediate => "LeftThumbIntermediate",
            Self::LeftThumbDistal => "LeftThumbDistal",
            Self::LeftIndexProximal => "LeftIndexProximal",
            Self::LeftIndexIntermediate => "LeftIndexIntermediate",
            Self::LeftIndexDistal => "LeftIndexDistal",
            Self::LeftMiddleProximal => "LeftMiddleProximal",
            Self::LeftMiddleIntermediate => "LeftMiddleIntermediate",
            Self::LeftMiddleDistal => "LeftMiddleDistal",
            Self::LeftRingProximal => "LeftRingProximal",
            Self::LeftRingIntermediate => "LeftRingIntermediate",
            Self::LeftRingDistal => "LeftRingDistal",
            Self::LeftLittleProximal => "LeftLittleProximal",
            Self::LeftLittleIntermediate => "LeftLittleIntermediate",
            Self::LeftLittleDistal => "LeftLittleDistal",
            Self::RightThumbProximal => "RightThumbProximal",
            Self::RightThumbIntermediate => "RightThumbIntermediate",
            Self::RightThumbDistal => "RightThumbDistal",
            Self::RightIndexProximal => "RightIndexProximal",
            Self::RightIndexIntermediate => "RightIndexIntermediate",
            Self::RightIndexDistal => "RightIndexDistal",
            Self::RightMiddleProximal => "RightMiddleProximal",
            Self::RightMiddleIntermediate => "RightMiddleIntermediate",
            Self::RightMiddleDistal => "RightMiddleDistal",
            Self::RightRingProximal => "RightRingProximal",
            Self::RightRingIntermediate => "RightRingIntermediate",
            Self::RightRingDistal => "RightRingDistal",
            Self::RightLittleProximal => "RightLittleProximal",
            Self::RightLittleIntermediate => "RightLittleIntermediate",
            Self::RightLittleDistal => "RightLittleDistal",
        }
    }

    /// Parent in this crate's normalized hierarchy (shoulder bones are absent).
    pub fn parent(self) -> Option<Self> {
        use Bone::*;
        Some(match self {
            Hips => return None,
            Spine => Hips,
            Chest => Spine,
            UpperChest => Chest,
            Neck => UpperChest,
            Head => Neck,
            LeftUpperArm | RightUpperArm => UpperChest,
            LeftLowerArm => LeftUpperArm,
            LeftHand => LeftLowerArm,
            RightLowerArm => RightUpperArm,
            RightHand => RightLowerArm,
            LeftUpperLeg | RightUpperLeg => Hips,
            LeftLowerLeg => LeftUpperLeg,
            LeftFoot => LeftLowerLeg,
            RightLowerLeg => RightUpperLeg,
            RightFoot => RightLowerLeg,
            LeftThumbProximal => LeftHand,
            LeftThumbIntermediate => LeftThumbProximal,
            LeftThumbDistal => LeftThumbIntermediate,
            LeftIndexProximal => LeftHand,
            LeftIndexIntermediate => LeftIndexProximal,
            LeftIndexDistal => LeftIndexIntermediate,
            LeftMiddleProximal => LeftHand,
            LeftMiddleIntermediate => LeftMiddleProximal,
            LeftMiddleDistal => LeftMiddleIntermediate,
            LeftRingProximal => LeftHand,
            LeftRingIntermediate => LeftRingProximal,
            LeftRingDistal => LeftRingIntermediate,
            LeftLittleProximal => LeftHand,
            LeftLittleIntermediate => LeftLittleProximal,
            LeftLittleDistal => LeftLittleIntermediate,
            RightThumbProximal => RightHand,
            RightThumbIntermediate => RightThumbProximal,
            RightThumbDistal => RightThumbIntermediate,
            RightIndexProximal => RightHand,
            RightIndexIntermediate => RightIndexProximal,
            RightIndexDistal => RightIndexIntermediate,
            RightMiddleProximal => RightHand,
            RightMiddleIntermediate => RightMiddleProximal,
            RightMiddleDistal => RightMiddleIntermediate,
            RightRingProximal => RightHand,
            RightRingIntermediate => RightRingProximal,
            RightRingDistal => RightRingIntermediate,
            RightLittleProximal => RightHand,
            RightLittleIntermediate => RightLittleProximal,
            RightLittleDistal => RightLittleIntermediate,
        })
    }
}

/// Evidence provenance; lost bones are omitted from wire output.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum BoneSource {
    Measured,
    Inferred,
    Lost,
}

/// A local transform relative to the normalized T-pose, in Unity coordinates.
#[derive(Debug, Clone, Copy)]
pub struct BonePose {
    pub bone: Bone,
    pub position: Vec3,
    pub rotation: Quat,
    pub source: BoneSource,
}

/// VMC protocol calibration state values.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[repr(i32)]
pub enum CalibrationState {
    #[default]
    Uncalibrated = 0,
    Waiting = 1,
    Calibrating = 2,
    Calibrated = 3,
}

/// Caller-owned status; solving does not claim an avatar is loaded or calibrated.
#[derive(Debug, Clone, Copy, Default)]
pub struct VmcStatus {
    pub loaded: bool,
    pub calibration: CalibrationState,
    pub tracking: bool,
}

/// One frame; the root is the hips world transform, Hips local is identity/zero.
#[derive(Debug, Clone, Default)]
pub struct HumanoidFrame {
    pub root: Option<Pose3>,
    pub root_source: Option<BoneSource>,
    pub bones: Vec<BonePose>,
    pub status: VmcStatus,
}

/// Fresh, caller-aligned normalized bone orientations, in the internal RH world.
/// Controller/HMD mounting rotations must already have been removed by the caller.
#[derive(Debug, Clone, Copy, Default)]
pub struct VrOverrides {
    pub head: Option<Pose3>,
    pub left_wrist: Option<Pose3>,
    pub right_wrist: Option<Pose3>,
}

/// Normalized identity-rotation T-pose local translations in Unity metres.
/// Supply the receiver's normalized rest offsets to preserve its proportions.
#[derive(Debug, Clone)]
pub struct NormalizedRest {
    pub positions: [Vec3; 48],
}

impl Default for NormalizedRest {
    fn default() -> Self {
        Self {
            positions: {
                let body = [
                    Vec3::zeros(),
                    Vec3::new(0., 0.15, 0.),
                    Vec3::new(0., 0.15, 0.),
                    Vec3::new(0., 0.12, 0.),
                    Vec3::new(0., 0.08, 0.),
                    Vec3::new(0., 0.12, 0.),
                    Vec3::new(-0.2, 0., 0.),
                    Vec3::new(-0.3, 0., 0.),
                    Vec3::new(-0.25, 0., 0.),
                    Vec3::new(0.2, 0., 0.),
                    Vec3::new(0.3, 0., 0.),
                    Vec3::new(0.25, 0., 0.),
                    Vec3::new(-0.1, 0., 0.),
                    Vec3::new(0., -0.45, 0.),
                    Vec3::new(0., -0.45, 0.),
                    Vec3::new(0.1, 0., 0.),
                    Vec3::new(0., -0.45, 0.),
                    Vec3::new(0., -0.45, 0.),
                ];
                std::array::from_fn(|i| {
                    if i < body.len() {
                        return body[i];
                    }
                    let (side, finger, segment) = Bone::ALL[i].finger().expect("finger bone");
                    let sign = if side == HandSide::Left { -1. } else { 1. };
                    if segment == 0 {
                        Vec3::new(
                            sign * if finger == 0 { 0.025 } else { 0.08 },
                            0.,
                            -(finger as f64 - 2.5) * 0.02,
                        )
                    } else {
                        coords::reflect_position(finger_rest(side, finger))
                            * if segment == 1 { 0.035 } else { 0.025 }
                    }
                })
            },
        }
    }
}

#[derive(Clone, Copy)]
struct Target {
    q: Quat,
    source: BoneSource,
}

impl Target {
    fn inferred(q: Quat) -> Self {
        Self {
            q,
            source: BoneSource::Inferred,
        }
    }
}

/// Stateful only for quaternion sign continuity; never fills or holds lost joints.
pub struct HumanoidSolver {
    rest: NormalizedRest,
    previous: [Option<Quat>; 48],
    previous_root: Option<Quat>,
}

impl Default for HumanoidSolver {
    fn default() -> Self {
        Self {
            rest: NormalizedRest::default(),
            previous: [None; 48],
            previous_root: None,
        }
    }
}

impl HumanoidSolver {
    /// Use normalized rest translations; rotations are identity at T-pose.
    pub fn new(rest: NormalizedRest) -> Result<Self, VmcError> {
        if !rest.positions.iter().all(finite_position) || rest.positions[0].norm() > 1e-9 {
            return Err(VmcError::Configuration);
        }
        Ok(Self {
            rest,
            ..Self::default()
        })
    }

    /// Clear sign history after a world change or a new subject.
    pub fn reset(&mut self) {
        self.previous = [None; 48];
        self.previous_root = None;
    }

    /// Solve current evidence only. Unknown tracking modes conservatively infer.
    pub fn solve(
        &mut self,
        joints: &[JointPose; JOINT_COUNT],
        vr: Option<&VrOverrides>,
    ) -> HumanoidFrame {
        self.solve_details(joints, vr, None, &[None, None])
    }

    /// Add current head/hand evidence, in the same RH world as the body joints.
    pub fn solve_details(
        &mut self,
        joints: &[JointPose; JOINT_COUNT],
        vr: Option<&VrOverrides>,
        head: Option<&HeadEstimate>,
        hands: &[Option<HandEstimate>; 2],
    ) -> HumanoidFrame {
        use Bone::*;
        use Joint::*;
        let point = |j: Joint| -> Option<(Vec3, BoneSource)> {
            let p = &joints[j.index()];
            if p.joint != j || p.quality == TrackingQuality::Lost {
                return None;
            }
            let position = p.position.filter(finite_position)?;
            let source = match (p.quality, p.mode) {
                (TrackingQuality::Good, TrackingMode::MultiView) => BoneSource::Measured,
                _ => BoneSource::Inferred,
            };
            Some((position, source))
        };
        let evidence = |ids: &[Joint]| -> Option<BoneSource> {
            ids.iter()
                .try_fold(BoneSource::Measured, |s, j| Some(s.max(point(*j)?.1)))
        };
        let pair = |a, b| Some((point(a)?.0 + point(b)?.0) * 0.5);
        let hips: Option<Vec3> = pair(LeftHip, RightHip);
        let shoulders: Option<Vec3> = pair(LeftShoulder, RightShoulder);
        let ears: Option<Vec3> = pair(LeftEar, RightEar);
        let up = hips.zip(shoulders).map(|(h, s)| s - h);
        let pelvis = (|| {
            Some(Target {
                q: body_frame(
                    point(RightHip)?.0 - point(LeftHip)?.0,
                    up.unwrap_or(Vec3::y()),
                )?,
                source: if up.is_some() {
                    evidence(&[LeftHip, RightHip, LeftShoulder, RightShoulder])?
                } else {
                    BoneSource::Inferred
                },
            })
        })();
        let chest = (|| {
            Some(Target {
                q: body_frame(
                    point(RightShoulder)?.0 - point(LeftShoulder)?.0,
                    up.or_else(|| ears.zip(shoulders).map(|(e, s)| e - s))
                        .unwrap_or(Vec3::y()),
                )?,
                source: evidence(&[LeftShoulder, RightShoulder])?.max(if up.is_some() {
                    evidence(&[LeftHip, RightHip])?
                } else {
                    BoneSource::Inferred
                }),
            })
        })();
        let reference = pelvis.unwrap_or(Target::inferred(Quat::identity()));
        let upper_reference = chest.unwrap_or(reference);
        let mut targets = [None; 48];
        targets[Hips as usize] = pelvis;
        if hips.is_some() && shoulders.is_some() && pelvis.is_some() && chest.is_some() {
            targets[Spine as usize] = pelvis;
            targets[Chest as usize] = chest;
            targets[UpperChest as usize] = chest;
        }
        if let Some((e, s)) = ears.zip(shoulders) {
            if let Some(q) = swing(upper_reference.q * Vec3::y(), e - s) {
                targets[Neck as usize] = Some(Target::inferred(q * upper_reference.q));
            }
            if let Some(q) = point(RightEar).zip(point(LeftEar)).and_then(|(r, l)| {
                let right = r.0 - l.0;
                if let Some((nose, _)) = point(Nose) {
                    let back = unit(e - nose)?;
                    let x = unit(right - back * right.dot(&back))?;
                    body_frame(x, back.cross(&x))
                } else {
                    body_frame(right, e - s)
                }
            }) {
                targets[Head as usize] = Some(Target {
                    q,
                    source: evidence(&[Nose, LeftEar, RightEar, LeftShoulder, RightShoulder])
                        .unwrap_or(BoneSource::Inferred),
                });
            }
        }
        for (
            arm,
            forearm,
            hand,
            thigh,
            shin,
            foot,
            sh,
            el,
            wr,
            h,
            k,
            a,
            heel,
            toes,
            sign,
            vr_hand,
        ) in [
            (
                LeftUpperArm,
                LeftLowerArm,
                LeftHand,
                LeftUpperLeg,
                LeftLowerLeg,
                LeftFoot,
                LeftShoulder,
                LeftElbow,
                LeftWrist,
                LeftHip,
                LeftKnee,
                LeftAnkle,
                LeftHeel,
                [LeftBigToe, LeftSmallToe, LeftFootTip],
                -1.,
                vr.and_then(|v| v.left_wrist),
            ),
            (
                RightUpperArm,
                RightLowerArm,
                RightHand,
                RightUpperLeg,
                RightLowerLeg,
                RightFoot,
                RightShoulder,
                RightElbow,
                RightWrist,
                RightHip,
                RightKnee,
                RightAnkle,
                RightHeel,
                [RightBigToe, RightSmallToe, RightFootTip],
                1.,
                vr.and_then(|v| v.right_wrist),
            ),
        ] {
            for (bone, start, end, rest_direction, fallback) in [
                (arm, sh, el, Vec3::x() * sign, upper_reference),
                (forearm, el, wr, Vec3::x() * sign, upper_reference),
                (thigh, h, k, -Vec3::y(), reference),
                (shin, k, a, -Vec3::y(), reference),
            ] {
                let parent = bone
                    .parent()
                    .and_then(|p| targets[p as usize])
                    .unwrap_or(fallback);
                targets[bone as usize] = (|| {
                    Some(Target {
                        q: swing(parent.q * rest_direction, point(end)?.0 - point(start)?.0)?
                            * parent.q,
                        source: evidence(&[start, end])?.max(parent.source),
                    })
                })();
            }
            if point(wr).is_some() {
                targets[hand as usize] = targets[forearm as usize].map(|t| Target::inferred(t.q));
            }
            if let Some(pose) = vr_hand.filter(valid_pose) {
                targets[hand as usize] = Some(Target {
                    q: pose.rotation,
                    source: BoneSource::Measured,
                });
            }
            let toe_points: Vec<_> = toes.into_iter().filter_map(point).collect();
            if let (Some(heel_point), Some(_)) = (point(heel), point(a))
                && !toe_points.is_empty()
            {
                let toe =
                    toe_points.iter().fold(Vec3::zeros(), |p, t| p + t.0) / toe_points.len() as f64;
                if let Some(z) = unit(heel_point.0 - toe) {
                    let right = reference.q * Vec3::x();
                    if let Some(y) = unit(z.cross(&right))
                        && let Some(q) = body_frame(y.cross(&z), y)
                    {
                        targets[foot as usize] = Some(Target {
                            q,
                            source: toe_points
                                .iter()
                                .fold(heel_point.1, |s, t| s.max(t.1))
                                .max(point(a).map_or(BoneSource::Inferred, |p| p.1))
                                .max(BoneSource::Inferred), // Foot roll lacks a reliable surface normal.
                        });
                    }
                }
            }
        }
        if let Some(h) =
            head.filter(|h| h.quality != TrackingQuality::Lost && valid_rotation(h.rotation))
        {
            targets[Head as usize] = Some(Target {
                q: h.rotation,
                source: if h.source != HeadSource::Body {
                    detail_source(h.quality, h.mode)
                } else {
                    BoneSource::Inferred
                },
            });
        }
        if let Some(pose) = vr.and_then(|v| v.head).filter(valid_pose) {
            targets[Head as usize] = Some(Target {
                q: pose.rotation,
                source: BoneSource::Measured,
            });
        }
        if let Some(head) = targets[Head as usize] {
            targets[Neck as usize] = Some(Target {
                q: upper_reference.q.slerp(&head.q, 0.4),
                source: head.source.max(upper_reference.source),
            });
        }
        for side in HandSide::BOTH {
            let Some(hand) = hands[side.index()]
                .as_ref()
                .filter(|h| h.side == side && h.quality != TrackingQuality::Lost)
            else {
                continue;
            };
            let bone = if side == HandSide::Left {
                LeftHand
            } else {
                RightHand
            };
            let palm = palm_frame(hand);
            let source = if palm.is_some() {
                detail_source(hand.quality, hand.mode)
            } else {
                BoneSource::Inferred
            };
            let override_pose = vr
                .and_then(|v| {
                    if side == HandSide::Left {
                        v.left_wrist
                    } else {
                        v.right_wrist
                    }
                })
                .filter(valid_pose);
            // Fresh normalized VR wrist overrides remain higher priority than palm geometry.
            if override_pose.is_none()
                && let Some(palm) = palm
            {
                targets[bone as usize] = Some(Target { q: palm, source });
            }
            let Some(wrist) = targets[bone as usize] else {
                continue;
            };
            let palm = palm.unwrap_or(wrist.q);
            for finger in 0..5 {
                let start = 1 + 4 * finger;
                let Some(points) = hand.points[start..start + 4]
                    .iter()
                    .copied()
                    .collect::<Option<Vec<_>>>()
                else {
                    continue;
                };
                if !points.iter().all(finite_position) {
                    continue;
                }
                let mut parent = palm;
                let mut local_rotations = Vec::with_capacity(3);
                for segment in 0..3 {
                    let Some(direction) = unit(points[segment + 1] - points[segment]) else {
                        break;
                    };
                    let first = 18 + side.index() * 15 + finger * 3;
                    // Distal direction continues the last available normalized rest segment.
                    let rest = unit(coords::reflect_position(
                        self.rest.positions[first + (segment + 1).min(2)],
                    ))
                    .unwrap_or_else(|| finger_rest(side, finger));
                    let local = limited_finger(parent.inverse() * direction, rest, segment);
                    local_rotations.push(local);
                    parent *= local;
                }
                // Omit the whole chain when any segment is unusable.
                if local_rotations.len() != 3 {
                    continue;
                }
                let mut parent = wrist.q;
                for (segment, local) in local_rotations.into_iter().enumerate() {
                    parent *= local;
                    targets[18 + side.index() * 15 + finger * 3 + segment] =
                        Some(Target { q: parent, source });
                }
            }
        }
        let root = hips.zip(pelvis).map(|(position, t)| Pose3 {
            position: coords::reflect_position(position),
            rotation: continuous(coords::reflect_rotation(t.q), &mut self.previous_root),
        });
        if root.is_none() {
            self.previous_root = None;
        }
        let mut frame = HumanoidFrame {
            root,
            root_source: root.map(|_| reference.source),
            ..HumanoidFrame::default()
        };
        for bone in Bone::ALL {
            let i = bone as usize;
            let Some(target) = targets[i] else {
                self.previous[i] = None;
                continue;
            };
            let parent =
                bone.parent()
                    .and_then(|p| targets[p as usize])
                    .unwrap_or(if bone == Hips {
                        reference
                    } else if matches!(bone, LeftUpperArm | RightUpperArm | Neck | Head) {
                        upper_reference
                    } else {
                        reference
                    });
            let local = parent.q.inverse() * target.q;
            frame.bones.push(BonePose {
                bone,
                position: self.rest.positions[i],
                rotation: continuous(coords::reflect_rotation(local), &mut self.previous[i]),
                source: target.source.max(parent.source),
            });
        }
        frame.status.tracking = !frame.bones.is_empty();
        frame
    }
}

pub(crate) fn finite_position(p: &Vec3) -> bool {
    p.iter().all(|v| v.is_finite() && v.abs() < 1e6)
}

fn valid_rotation(q: Quat) -> bool {
    q.coords.iter().all(|v| v.is_finite()) && (q.norm_squared() - 1.).abs() < 1e-6
}

fn detail_source(quality: TrackingQuality, mode: TrackingMode) -> BoneSource {
    match (quality, mode) {
        (TrackingQuality::Good, TrackingMode::MultiView | TrackingMode::Monocular) => {
            BoneSource::Measured
        }
        _ => BoneSource::Inferred,
    }
}

fn finger_rest(side: HandSide, finger: usize) -> Vec3 {
    let sign = if side == HandSide::Left { -1. } else { 1. };
    // Open T-pose: fingers lateral, palms down; thumb spreads 45 degrees forward.
    Vec3::new(sign, 0., if finger == 0 { -1. } else { 0. }).normalize()
}

fn palm_frame(hand: &HandEstimate) -> Option<Quat> {
    let point = |i: usize| hand.points[i].filter(finite_position);
    let sign = if hand.side == HandSide::Left { -1. } else { 1. };
    let x = unit((point(9)? - point(0)?) * sign)?;
    let across = point(17)? - point(5)?;
    let z = unit(across - x * across.dot(&x))?;
    body_frame(x, z.cross(&x))
}

fn limited_finger(direction: Vec3, rest: Vec3, segment: usize) -> Quat {
    let forward = direction.dot(&rest);
    let up = unit(Vec3::y() - rest * rest.y)
        .or_else(|| unit(Vec3::z() - rest * rest.z))
        .expect("orthogonal rest basis");
    let side = up.cross(&rest);
    let lateral = direction.dot(&side);
    // Spread is undefined when a segment points straight into the palm.
    let spread = if forward.hypot(lateral) < 1e-6 {
        0.
    } else {
        lateral.atan2(forward.abs())
    }
    .clamp(
        -if segment == 0 { 20_f64 } else { 5_f64 }.to_radians(),
        if segment == 0 { 20_f64 } else { 5_f64 }.to_radians(),
    );
    let flex = (-direction.dot(&up))
        .atan2(forward)
        .clamp(-20_f64.to_radians(), 100_f64.to_radians());
    Quat::from_axis_angle(&nalgebra::Unit::new_unchecked(up), spread)
        * Quat::from_axis_angle(&nalgebra::Unit::new_normalize(rest.cross(&-up)), flex)
}

pub(crate) fn valid_pose(p: &Pose3) -> bool {
    finite_position(&p.position)
        && p.rotation.coords.iter().all(|v| v.is_finite())
        && (p.rotation.norm_squared() - 1.).abs() < 1e-6
}

fn unit(v: Vec3) -> Option<Vec3> {
    let n = v.norm();
    (n.is_finite() && n > 1e-8).then(|| v / n)
}

// Same align-up/orthogonalize-right basis as the pure JS retargeter.
fn body_frame(right: Vec3, up: Vec3) -> Option<Quat> {
    let y = unit(up)?;
    let x = unit(right - y * right.dot(&y))?;
    let z = x.cross(&y);
    Some(Quat::from_rotation_matrix(
        &Rotation3::from_matrix_unchecked(Mat3::from_columns(&[x, y, z])),
    ))
}

fn swing(a: Vec3, b: Vec3) -> Option<Quat> {
    let a = unit(a)?;
    let b = unit(b)?;
    let d = a.dot(&b).clamp(-1., 1.);
    if d < -0.999999999 {
        let axis = unit(a.cross(&if a.x.abs() < 0.8 {
            Vec3::x()
        } else {
            Vec3::y()
        }))?;
        return Some(Quat::from_axis_angle(
            &nalgebra::Unit::new_unchecked(axis),
            std::f64::consts::PI,
        ));
    }
    let c = a.cross(&b);
    Some(Quat::new_normalize(Quaternion::new(1. + d, c.x, c.y, c.z)))
}

fn continuous(q: Quat, previous: &mut Option<Quat>) -> Quat {
    let q = if previous.is_some_and(|p| p.coords.dot(&q.coords) < 0.) {
        Quat::new_unchecked(-q.into_inner())
    } else {
        q
    };
    *previous = Some(q);
    q
}

/// Scale a position about an explicit floor/world anchor; heights must be metres.
/// Apply the same ratio to rest translations separately when desired.
pub fn normalize_height(
    position: Vec3,
    anchor: Vec3,
    subject_height_m: f64,
    target_height_m: f64,
) -> Result<Vec3, VmcError> {
    if !finite_position(&position)
        || !finite_position(&anchor)
        || !subject_height_m.is_finite()
        || !target_height_m.is_finite()
        || subject_height_m <= 0.
        || target_height_m <= 0.
    {
        return Err(VmcError::Configuration);
    }
    let p = anchor + (position - anchor) * (target_height_m / subject_height_m);
    if !finite_position(&p) {
        return Err(VmcError::InvalidPose);
    }
    Ok(p)
}
