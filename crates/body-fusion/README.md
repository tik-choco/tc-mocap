# mocap-body-fusion

Pure Rust single-person body fusion. All inputs must be in one calibrated world
frame: metres, right handed, +Y up, +Z backward. This crate has no network, image,
audio, recording or logging code.

## API

- `BodyFusion::new(FusionConfig)` constructs an empty engine.
- `set_camera(key, model, weight)` registers an externally validated calibration,
  binds the first accepted observation epoch, clears that camera's old history,
  and ramps participation over 250 ms. `set_camera_epoch` binds an explicit epoch.
  A changed epoch requires calibration to be registered again. `remove_camera`
  preserves the other histories, filters and bone estimates.
- `set_camera_weight(key, weight)` updates participation without clearing history
  or scaling detection scores. Zero pauses contribution; finite nonnegative
  weights are capped at 100. `camera_stats(key)` returns cumulative frame and
  per-joint selection/rejection counters for an installed camera. Recalibration
  preserves counters; removal ends their lifetime. Buffered frame reuse is
  included in joint-view counters.
- `set_model_bias(id, ModelBias)` supplies full-image pixel offsets and per-joint
  score multipliers. Default corrections are identity. Raw scores are weights,
  not probabilities; score calibration is the integrator's responsibility.
- `push_observation` consumes validated single-person observations. Calibration
  revision/size, camera epoch, duplicate frames and invalid detections are gated.
  The caller handles person identity and clock mapping before calling this API.
- `push_vr` caches finite device samples. Head constraints use a configurable
  HMD-local offset to the **Nose** joint; the default is `(0, -0.04, -0.10)` m.
  This default is a configurable prior, not a measured anatomical offset. Wrists
  have separate device-local offsets. Samples older than 80 ms or inconsistent
  by more than 350 mm are ignored when blending camera evidence. A missing wrist
  can use a fresh VR sample as Inferred evidence; VR alone never creates a body.
- `step(t)` returns eight stable tracker slots and 25 semantic joint results.
  `step_into(t, &mut output)` reuses `FusionOutput::default()` storage without
  hot-path allocation after camera setup. `step` necessarily allocates its owned
  eight-element tracker Vec. Backwards output times clamp to the previous step.
- `bone_lengths()` returns running robust left/right thigh, shank and foot lengths.

Lost joint positions are `None`. Consumers must skip tracker slots marked `Lost`,
including slots waiting for acquisition; their pose is not a sendable sample.
Hip position is mid-hip plus a pelvis-local configurable offset (default zero).
Foot position is the midpoint of heel and available toe centre, with ankle as
fallback. Tracker local -Z points forward, +Y up, +X right. Rotations are unit
quaternions; conversion to an OSC coordinate system belongs to the bridge.

## Head and articulated hands

Optional detail observations populate `FusionOutput.head` and `.hands`; absent
details never change body tracking. Head priority remains VR, face, then body.
Each hand has a wrist-anchored 23-parameter model: palm rotation and four angles
per finger (MCP flexion/abduction, PIP/DIP; thumb CMC two axes, MCP/IP). Three
warm-started block Gauss-Newton sweeps minimize score/participation-weighted Huber
reprojection through calibrated distortion, temporal and relaxed-hand priors,
soft joint-limit barriers and soft DIP = 0.7 PIP coupling. Hard limits bound
implausible poses. All retained views contribute, up to four per landmark.

Bone lengths start from forearm-scaled anatomical priors. Distinct, good
multiview observations with low residual and sufficient pixel separation teach
slow median-based updates. The model aligns to the body's fused wrist (or a
triangulated detail wrist if body tracking is absent); detector wrist offsets
are smoothed. Hand-swap checks remain in the observation path. Fits run only for
new observation sets or camera configuration changes, with fixed stack arrays.

A finger requires two distinct confident landmarks within the configured hold
window (at most 0.4 s). Otherwise only its observed palm root can remain; unseen
fingers are never generated. Partial finger evidence can infer its other links;
these outputs are Degraded/Inferred, and fully held hands are Predicted.
Coincident cameras and inconsistent reprojections cannot earn Good quality.
Single-view depth, thumb opposition/twist and individual palm geometry remain
uncertain. See [synthetic evaluation](../eval/reports/head-hand.md); real hand
accuracy is unverified.

## Estimation policy

Each camera has up to 64 packed frames and a 300 ms history, including reordered
frames. Interpolation requires joint-specific brackets at most 50 ms apart;
otherwise the nearest frame must be within 80 ms. Clock uncertainty, nearest
time offset and an interpolation curvature allowance reduce weights. Estimated
joint speed times uncertainty above 80 mm rejects a detection. Missing semantic
joints remain absent.

Up to four views are selected separately for each joint using score, camera
weight and ray diversity. Undistorted normalized homogeneous weighted DLT uses
a fixed 4x4 normal matrix. Pair consensus rejects gross outliers before five
Huber IRLS/Gauss-Newton iterations on scaled normalized reprojection residuals.
Final gates use distorted-image pixel residuals. Intersection angles below five
degrees or high remaining residual lower quality. Inconsistent multiple views
produce no new measurement; only a single valid view uses a previous-position /
learned-bone depth prior (or weak configured starting depth), always Monocular
and at most Degraded. Camera poses are never averaged.

Left/right leg assignments are tested against the live filtered skeleton before
insertion, using both sides' reprojection costs and a clear-improvement margin.
No swap is inferred without a prior. Joining views are checked against the
existing estimate, before their first contribution, and get gradual weights.
Calibration admission, sustained movement detection and independent calibration
validation remain caller responsibilities.

Temporal smoothing uses a velocity-assisted One-Euro filter: derivative smoothing
at the configured minimum cutoff and an adaptive position cutoff (default 8 Hz +
0.7 times speed). Position innovations are smoothed around constant-velocity
propagation to the next observed timestamp, reducing steady-motion lag. Updates use observation times;
reusing a frame does not refresh evidence age. Forward prediction stops after
30 ms. Gaps beyond 100 ms are Degraded and beyond 300 ms are Lost; thresholds
are configurable. Recovery after a Lost gap or a tracking-mode change resets
derivative prediction. Stale speed cannot gate fresh recovery observations.

Monocular body initialization prefers assumed standing sole support on the
calibrated floor when both feet are visible; a fresh HMD nose depth is a weaker
fallback when floor support is unavailable. Nose depth is not pelvis depth.
Only initial sole points use floor intersections; subsequent motion is not
projected onto the floor. A camera-facing depth plane avoids repeated noisy-ray
projection shrinkage. Existing multi-view position and learned segment lengths
remain priors. If no anchor exists, the configured 2.5 m ray depth is a weak
fallback. Every single-view measurement remains Monocular/Degraded. Initial
airborne/seated poses, depth-changing motion and wrong floors can invalidate
these priors; they are not a single-view 3D pose model.

Bone lengths use nine-sample running medians of trustworthy, plausible lengths,
with 25% outlier gates. Soft corrections pull implausible segment lengths back;
a basic collapsed-knee angle gate supplements them. These are regularizers,
not a full anatomical inverse-kinematics model.

### Partial-body completion and sending

After constraints, `completion.rs` completes hips from shoulders and a torso
frame, mirrors a missing shoulder/hip in a known body frame, and solves missing
elbows/knees from connected proximal/distal endpoints with two-bone IK. The
observed ear midpoint supplies torso up before a fresh configured HMD point;
the nose's forward attachment must not be interpreted as torso lean. A recent
frame or calibrated world up is a weaker orientation prior. A single camera
still produces Monocular/Degraded measurements. More cameras retain the existing
joint-specific robust weights rather than promoting every joint together.

Completion lengths use fixed 31-sample running medians, updated only by distinct
Good MultiView observations. Torso, widths and left/right limb segments are
learned separately. Before learning, `completion_lengths_m` supplies explicit
anatomical priors (torso/shoulder width/hip width/upper arm/forearm/thigh/shank:
0.48/0.40/0.28/0.30/0.26/0.43/0.43 m). A 0.5–1.6 learned-length gate rejects
implausible measurements; a tighter 25% gate protects learning. These are
configurable priors, not measured anatomy or accuracy guarantees. An unreachable
IK solution leaves the measured endpoints intact.

Generated points have zero views, Degraded quality and Inferred mode, or
Predicted mode if their connected support is held. They never teach lengths or
refresh histories. Missing measured joints can be held relative to a fresh body
frame for `completion_hold_s` (default 0.3 s, hard maximum 0.4 s); original
observation timestamps remain intact. Ankles and foot points are never invented.
Completely unseen knees/feet stay Lost; no fixed idle pose is sent. Hip/Chest and
limb trackers use the worst contributing mode: Predicted, Inferred, Monocular,
MultiView in descending order of uncertainty. Limb twist remains ambiguous and
its rotation quality is Degraded.
Chest is at the shoulder midpoint, with +X from left to right shoulder and +Y
up the torso. Knee/elbow origins are their hinges; +Y follows the projected
distal-to-proximal limb line and +X follows the hip/shoulder line, respectively.
Degenerate limb directions use the previous pelvis basis with Degraded rotation.

Every slot needs 0.3 s continuous availability before becoming sendable.
Short gaps use bounded joint holds without restarting acquisition. After a Lost
interval, acquisition starts again; returns within 1 s blend from the last sent
pose with an 80 ms time constant, at most 80 mm per step and 3 m/s. All three
limits are configurable and use elapsed ticks. A longer loss resets the pose.
Acquisition only changes tracker sendability; joint previews remain available.
`FusionStats` adds measured MultiView/Monocular, inferred and held joint counts,
bone rejection counts, and torso/left arm/right arm/left leg/right leg coverage.

Near reliable floor observations, a unilateral constraint prevents extrapolated
sole points from penetrating below the observed/floor lower bound. On impact it
retains the measured foot shape and predicted horizontal centre, discarding
inconsistent independent angular extrapolation. It does not alter airborne,
seated, distant-floor or Degraded evidence. Position/velocity filtering and the
30 ms prediction cap remain unchanged. This constraint is separate from stance
anchoring and does not change its admission or release thresholds.

Foot rotations use quaternion geodesic smoothing at observation times. A 1 Hz
filter of spatial angular velocity adapts the cutoff from half the configured
position cutoff (4 Hz by default), adding `8 * beta * angular_speed` Hz. Reused
timestamps cannot refresh rotation state; gaps over the Degraded interval reset
it. Degenerate foot geometry retains its existing transport/quality policy.

Contact requires low measured height, low speed and 80 ms of consistent stance.
Contact decisions use unanchored observations, a 4 Hz velocity estimate retained
across repeated output ticks, and observation freshness up to the Degraded
threshold. Only horizontal position is anchored. Lift, vertical/lateral motion, excessive
anchor displacement, seated geometry or unreliable evidence release contact.
Default displacement release is 20 mm horizontally or upwards from the contact
anchor. After release, reacquisition waits at least the Degraded interval and
requires speed below one quarter of the entry threshold plus the stance dwell.
This prevents low-speed slides from repeatedly reacquiring contact.
Feet are never forced onto the floor. Foot forward uses heel-to-toe centre; the
foot plane supplies the upward normal for both feet; a vertical plane uses the
knee/ankle direction to resolve its sign. Degenerate planes transport the previous
basis by the shortest rotation to the new forward axis to retain roll and lower
rotation quality, including vertical and opposite forward directions. Pelvis
rotation uses left-to-right hip direction (+X) and shoulder midpoint direction (+Y).

## Validation and limits

Unit tests generate calibrated distorted cameras and a moving synthetic skeleton
with deterministic pixel noise. Tests cover 2/4-camera accuracy, outliers, swaps,
dropout, bounded prediction, contact/lift/lateral/seated release, foot yaw and
collinear points, pelvis offsets, camera changes/epochs, angle degeneracy, view
caps, optional toes, monocular quality, bias correction and stale/inconsistent VR.

Run the ignored timing test in release mode:

```text
cargo test -p mocap-body-fusion --release --offline timing_four_cameras -- --ignored --nocapture
```

It measures only storage-reusing `step_into`, 4 cameras /
1 person / 25 joints, 100 warm-up calls and 2000 measured calls. Observation
generation, insertion, capture, inference,
transport and output sending are outside the timed interval. It is ignored in
ordinary tests because wall-clock timing depends on machine load.
An independent thread-local allocation test checks 180 completed four-camera
steps, including upper-body occlusion, without heap allocation after setup.

Synthetic tests are not hardware accuracy measurements. Real cameras, GPU,
Quest, phones, VRChat, end-to-end latency, two-hour stability, offset calibration
and performance during VR rendering remain unverified. Single-view absolute
depth cannot be recovered reliably, an outlier majority cannot be resolved
without independent evidence, and slow deliberate near-floor motion can be
temporarily anchored until the hysteresis release threshold is crossed.
