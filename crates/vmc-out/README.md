# mocap-vmc-out

Pure partial-body humanoid solving and VMC protocol OSC/UDP output. Desktop
integration is separate. No smoothing, pose logging, recording, receiver discovery,
avatar metadata messages, or network fallback is performed here.

## API

- `HumanoidSolver::solve(&[JointPose; 25], Option<&VrOverrides>)` accepts current
  fused RH joint positions in metres (+X anatomical right, +Y up, -Z forward).
  `JointPose` is currently defined in `mocap-body-fusion`.
- `solve_details(joints, vr, Option<&HeadEstimate>, &[Option<HandEstimate>; 2])`
  adds fused head/hand evidence in that same RH world; hand slots are Left, Right.
- `HumanoidFrame` contains an optional hips world transform (`root`), local bone
  transforms in Unity LH coordinates, provenance, and caller-owned status.
- `NormalizedRest` supplies the receiver's normalized T-pose local translations.
  All rest rotations must be identity. The default offsets form a generic skeleton,
  with hips at the origin and feet 0.9 m below them; they are not an avatar fit.
- `normalize_height(position, anchor, subject_height_m, target_height_m)` scales
  translation about an explicit floor/world anchor. It does not estimate height,
  move the floor, or modify bone rotations/rest offsets. Scale the rest offsets
  with the same ratio separately if changing skeleton size is intended.
- `encode_frame(frame, relative_seconds)` returns one bundle, or `NeedsSplit` if
  it cannot fit safely. `encode_frame_bundles` returns the complete frame as one
  or more datagrams of at most 1,200 bytes. `VmcSink::send` uses the latter.
- `VmcSink::new()` sends to `127.0.0.1:39539` at at most 60 Hz. `loopback` selects
  a local port/address and rate. `approved` requires `AuthorizedDestination`,
  constructed by checking a `privacy-policy::Destination` against the caller's
  `Policy`, and binds one explicit local interface. No DNS or wildcard bind.
  The caller must drop the sink when approval is revoked. The socket is non-blocking;
  OS queue pressure fails the current frame without waiting or retrying.

## Solving and missing evidence

The hips root carries the world position **and rotation**. `Hips` is a zero local
translation and identity local rotation under that root, avoiding double application.
Remaining translations are normalized T-pose offsets; rotations are local to the
hierarchy exposed by `Bone::parent`. The torso basis orthogonalizes anatomical right
against up, as in the pure UI retargeter. Head orientation priority is a fresh VR
override, fused head evidence, then ears/nose geometry. The neck receives 40% of
the chest-to-head rotation; the head receives the remaining local rotation. Their
composition preserves the selected yaw, pitch and roll. Body-source heads are
inferred. Good face/hand detail evidence in MultiView or Monocular mode is marked
Measured (observed evidence, not a claim of accuracy); degraded/predicted/inferred
details are Inferred. Parent-basis uncertainty still propagates.

Limbs use shortest-arc swings, then remove the parent world rotation. Hands use
wrist, index MCP, middle MCP and little MCP for a palm basis; otherwise they inherit
the forearm as inferred. A normalized VR wrist override retains priority. Finger
angles are measured relative to the camera palm, then composed under that wrist.
Foot forward comes from heel to available toe points; foot roll uses the torso's
right axis and is inferred. Toes and shoulder/clavicle bones are not emitted.
Segment twist is underdetermined from joint positions.

The default normalized T-pose has palms facing down (-Y), four fingers pointing
laterally (left -X, right +X), and all three thumb segments spread 45 degrees
toward forward (internal RH -Z, Unity LH +Z). Rest bone rotations are identity, including thumbs; thumb
rest translations encode that diagonal. Segment directions come from normalized
rest child translations; the distal bone continues the preceding rest segment.
Each finger uses all four points, and all three bones are omitted if any point is
missing/invalid or a segment is degenerate. When a palm anchor is missing, other
complete fingers can use the current inferred forearm/wrist basis; without any
current wrist basis they are omitted. Joint
flexion is clamped to -20..100 degrees, abduction to +/-20 degrees proximally and
+/-5 degrees at the other joints; axial twist is not estimated. At 90-degree
flexion, unobservable spread uses zero. These are approximate anatomical limits,
not personalized anatomy or a thumb opposition model. Open/fist/point tests are
synthetic; camera and receiver fidelity is unverified.

`BoneSource` is `Measured`, `Inferred`, or `Lost`. Only Good + MultiView joint
evidence is measured; degraded, monocular, predicted, inferred, and future modes
are conservatively inferred. Contributing parent-basis uncertainty is propagated.
There is no source extension on the wire. Lost joints, absent/invalid positions,
mislabelled slots and degenerate directions do not produce a bone message. This
crate never generates idle limbs or prolongs lost evidence. Quaternion signs are
kept in the previous hemisphere per bone/root; no angular smoothing is added.

Omitting a bone means **not sending its message**. It does not reset the receiver:
its previous value, animation, or other input remains. Surviving descendants can
still be sent when an ancestor is absent. Their local rotations use a current
torso reference (or identity when unavailable), marked inferred; the receiver's
retained ancestor may differ, so coherent partial-body composition requires a
receiver that supplies a compatible reference/rest pose. A missing root is omitted.
Shoulder-only capture can therefore drive arms without inventing hip/leg messages.

VR overrides are optional fresh RH **normalized bone** world orientations, already
aligned by the caller. Raw HMD/controller orientations require mounting offsets
and do not directly represent humanoid bone rotations. Only head/hand orientations
are overridden; device positions never replace missing fused joints. The caller
must enforce freshness, space identity and mounting calibration before supplying
an override. Non-finite or non-unit override poses are ignored.

## Exact emitted OSC profile

Based on the [public VMC protocol specification](https://protocol.vmc.info/english).
Each datagram is a flat immediate OSC bundle (timetag `(0, 1)`). The frame's messages
are ordered as below; bones are in `Bone::ALL` order. Messages are never cut across
datagrams. Status/time occur only in the first bundle. UDP loss/reordering can
leave a partial frame: OSC/VMC provides no frame transaction in this subset.

| Address | Ordered argument types and meaning |
|---|---|
| `/VMC/Ext/OK` | `int loaded`, `int calibration_state`, `int calibration_mode`, `int tracking_status` (v2.7 layout) |
| `/VMC/Ext/T` | `float relative_seconds` |
| `/VMC/Ext/Root/Pos` | `string "root"`, `float px, py, pz, qx, qy, qz, qw` (v2.0 layout) |
| `/VMC/Ext/Bone/Pos` | `string bone_name`, `float px, py, pz, qx, qy, qz, qw` |

`loaded` is 0/1 and is set by the caller, not inferred from tracking. Calibration
state is Uncalibrated=0, Waiting=1, Calibrating=2, Calibrated=3; the caller sets it.
Mode is always Normal=0; tracking is 0/1. The solver sets tracking to whether any
bone survived, independently of loaded/calibrated state. Their defaults are false
and Uncalibrated. Caller overrides are permitted. No MR scale/offset is sent.

Exact bone names: `Hips`, `Spine`, `Chest`, `UpperChest`, `Neck`, `Head`,
`LeftUpperArm`, `LeftLowerArm`, `LeftHand`, `RightUpperArm`, `RightLowerArm`,
`RightHand`, `LeftUpperLeg`, `LeftLowerLeg`, `LeftFoot`, `RightUpperLeg`,
`RightLowerLeg`, `RightFoot`.
The additional 30 names are `Left`/`Right` + `Thumb`/`Index`/`Middle`/`Ring`/`Little`
and `Proximal`/`Intermediate`/`Distal` (for example `LeftThumbProximal`). They follow
their respective Hand parents in `Bone::ALL`, for a maximum of 48 bones. Bundle
splitting retains the 1,200-byte ceiling and the 60 Hz frame rate cap.

Positions are parent-local rest translations (metres); rotations are unit
quaternions in Unity LH basis, with position reflection `S p` and rotation `S R S`,
`S = diag(1, 1, -1)`. The quaternion equivalent is `(-x, -y, z, w)`. A deterministic
random-input test compares the conversion to `mocap-vrchat-bridge`.

## Compatibility limits / unverified

This is an intentionally partial, normalized T-pose profile, not a complete avatar
sender. The public specification describes all humanoid bones, and recommends
original, non-normalized VRM 1 transforms; receivers applying these transforms
directly to original bones can produce incorrect orientation/proportions. Configure
normalized retargeting and matching rest translations on the receiver, or add an
avatar-specific adapter before using such a receiver. The hips-pivot root also
requires matching receiver origin semantics. Eye/toe pose, clavicles,
expressions, model loading and avatar-file paths are not transmitted.

Actual receiver behavior for partial omission, the v2.7 status extension, normalized
VRM 0/1 retargeting, and hips-pivot roots is **unverified**. Real cameras, VR inputs,
GPU rendering and LAN receiver interoperability are **未検証 / unverified**.
Tests use synthetic joints and local UDP only.

The sender accepts only `Purpose::VmcOutput`. Loopback is allowed; private LAN/ULA
requires a separate exact-endpoint `Policy::approve_vmc_output` approval. Quest OSC
approval does not authorize VMC. Public and link-local destinations are refused.
The desktop integration provides session-only approval through its local admin UI.
