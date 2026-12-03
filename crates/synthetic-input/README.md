# Synthetic input

Local, deterministic fixtures for replay, fusion, protocol and state-management
tests. The crate performs no network access, audio capture, logging or file I/O.
Runtime dependencies are `mocap-core`, `nalgebra`, `rand` and `serde`.

```rust
use mocap_synthetic_input::scenario::{EventKind, ScenarioDescription};

let description = ScenarioDescription::camera_ring(42, 32, 10.0)?;
let mut replay = description.replay()?;
let reference = replay.truth_at(0.5);
for event in &mut replay {
    match event.kind {
        EventKind::Observation(packet) => {
            // Feed packet.observation to a consumer at event.at.
            // Compare against ground truth at packet.exposure_time.
        }
        EventKind::Vr(packet) => { /* Deliver packet.sample to VrReplaySource. */ }
        EventKind::Fault(transition) => { /* Exercise lifecycle handling. */ }
        EventKind::RawObservation(frame) => { /* Encode raw numeric fields for validation tests. */ }
    }
}
# Ok::<(), mocap_synthetic_input::ConfigError>(())
```

`ScenarioDescription` implements serde serialization and deserialization. A
consumer can call `serde_json::to_string_pretty` / `from_str`, then `validate` or
`replay`. JSON parsing is intentionally outside the runtime crate; enable the
consumer's `serde_json` `float_roundtrip` feature when exact float recovery is
needed. Keep the seed, description and dependency versions fixed for reproducible
random streams. Invalid-number faults use symbolic `nan` or `out_of_range` modes
in JSON and become raw IEEE numeric fields only during replay.

The skeleton has all 25 core joints, height-scaled proportions and analytic
two-bone legs. Internal coordinates are metres, right-handed, +Y up, +Z back,
with floor y=0. Identity tracker orientation faces -Z; hip origin is the pelvis
midpoint and foot origins are ankles. Foot contact means a sole touches the floor;
the simple turn script and zero-lift steps can slide while remaining in contact.
The HMD reference is the nose joint plus a configurable local offset, because the
fixed joint contract has no separate head-center joint.

Face and hand details are analytic truth generated independently of the fusion
estimator. They preserve body joints, clocks and body observation random streams
unless body-head animation is explicitly enabled. Hand fingers extend along local
-Y and curl toward the palm at -Z; the left thumb lies on -X and the right on +X.
The open/fist/point cycle lasts 12 seconds and uses per-finger curl parameters.
Palm bases and digit lengths remain fixed while the wrist moves rigidly.

The three digit links have flexions `curl * [0.9, 0.9, 0.55]` radians, measured
from the open digit direction and then between successive links. Their cumulative
directions are therefore `curl * [0.9, 1.8, 2.35]`, not three independent joint
flexions. The thumb has a fixed 0.65 radian spread: its wrist-to-CMC vector is not
the open digit direction, so that geometric base angle is not a zero-at-open
flexion. Thumb opposition, palm cupping and independently moving finger spread
are outside this fixture; successful fitting here does not validate those motions.

Each camera has independent fps, pixel noise, per-joint dropout, depth-order
occlusion, raw score range, model id, physical exposure offset/jitter, clock
offset/drift and delivery latency/jitter. Detections outside the distorted image
are omitted. `ObservationPacket` retains exact exposure time, source clock time,
ground-truth mapping and advertised calibration. Bad calibration changes only
the advertised model, while the true model continues projecting detections.

Faults use half-open exposure intervals. Stalls, disconnections and device locks
suppress new observations; already captured frames may arrive afterwards.
Reconnect increments session and camera epoch; unlock increments camera epoch.
Clock reset creates a new clock id and a persistent new origin. A flood uses the
largest active multiplier and stops at interval end. Mirroring reflects world X;
left/right swaps change semantic labels. Invalid raw fields never enter valid
core observations. For overlapping timestamp/raw faults, the last configured
effect wins; extrinsic perturbations compose in description order.

Replay yields events in delivery-time order, including jitter-induced frame
reordering, and drains pending delivery after the scenario duration. It retains
only future fault transitions and observations in flight, so a long duration
does not allocate all frames in advance. A positive unsynchronized timestamp
extends delivery to at least that timestamp plus one nanosecond to preserve the
core `received_at > frame_time` contract; `exposure_time` remains the true instant.

Limits: 32 synthetic cameras, at most one day of simulated time, 1024 faults,
camera/VR rates up to 1000 Hz, and flood rates up to 10000 Hz per camera. The motion
path is linear at constant velocity. Occlusion uses projected joint depth and
proximity, without a body mesh or rendered images. These fixtures do not establish
real camera capacity, human-motion accuracy or end-to-end hardware latency.

Run from the workspace root:

```text
cargo --offline fmt -p mocap-synthetic-input
cargo clippy -p mocap-synthetic-input --all-targets --offline --locked -- -D warnings
cargo test -p mocap-synthetic-input --offline --locked
cargo test -p mocap-synthetic-input --offline --locked generate_32_cameras_reports_time -- --nocapture
```

The timing test streams 10 seconds from 32 cameras at 30 fps plus three VR devices
at 90 Hz, checks event counts and order, prints actual elapsed generation time,
and requires generation to finish within the simulated 10 seconds. It measures
this fixture generator only, excluding compilation, inference, fusion and OSC.
