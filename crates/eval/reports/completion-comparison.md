# Partial-body completion

Synthetic data — not a real-world accuracy measurement.

Full aggregate results are in [completion-suite.json](completion-suite.json).
The baseline is the existing `target/eval-suite.json` (22 release fixtures).
The completion suite retains those fixtures and adds five, with the same seed,
1 px Gaussian noise, 30 Hz capture, 20 ms delivery and 60 Hz fusion output.
No synthetic truth is passed into fusion.

## Camera count sweep

The walking rig uses nested prefixes of the same four-camera layout. Accuracy
does not follow camera count alone: view geometry, evidence and temporal lag
still matter. These are measured absolute errors, without alignment fitting.

| Cameras | Hip mean / p95 mm | Left / right foot p95 mm |
|---|---:|---:|
| 1 | 140.49 / 140.93 | 429.55 / 32.96 |
| 2 | 4.53 / 7.89 | 34.42 / 36.41 |
| 3 | 3.90 / 6.82 | 35.70 / 34.97 |
| 4 | 3.20 / 5.67 | 36.52 / 34.87 |

Hip error decreases on this sweep; foot error is not monotonic. The walking
fixture starts with a lifted foot, invalidating the one-camera standing-floor
initialization prior. That foot's 430 mm p95 is a known limitation, not useful
precision. Such outputs remain Degraded/Monocular (or briefly Predicted).
Additional views resolve depth but do not remove the existing motion/settling
error. A third/fourth camera therefore must not be advertised as guaranteeing a
particular real-world accuracy level.

## Completely hidden legs

All hip/leg/foot detections are absent throughout these fixtures. Seated
fixtures lower the pelvis and move the feet forward analytically. Only the
visible upper-body observations and fresh optional VR devices reach fusion.

| Scenario | Hip p95 mm | Chest p95 mm | Elbow L/R p95 mm | Sent knee/foot samples |
|---|---:|---:|---:|---:|
| seated-upper-body-1cam | 161.71 | 156.84 | 133.45 / 133.66 | 0 |
| seated-upper-body-2cam | 36.68 | 8.38 | 11.58 / 11.80 | 0 |
| occluded-legs (4 cameras) | 33.30 | 5.60 | 8.35 / 7.22 | 0 |

Hip/Chest are Inferred; observed elbows retain Monocular or MultiView evidence.
Each available upper-body slot has 277 sent samples and nine acquisition-wait
Lost samples in the unchanged 286-tick accuracy window. Each knee/foot has 286
Lost samples and no substituted error distribution. Torso length was never
observable here: Hip uses the explicit 0.48 m torso prior, so even multi-view
torso completion retains an anatomical bias. Camera ears take priority over the
HMD-to-nose offset for torso up; treating that forward offset as lean initially
caused a 358 mm synthetic two-camera Hip error and was corrected before this
report.

Focused distorted-camera tests additionally hide elbows and knees: 1/2-camera
upper-body Hip/Chest/elbow errors remain below stated 250/100 mm tolerances;
a previously learned hidden knee with measured Hip+ankle remains within 10 mm.
These fixture tolerances are regression checks, not hardware accuracy claims.

## Existing scenario differences

Acquisition intentionally waits 0.3 s. Ordinary fusion replay starts at 1.1 s,
so first sendable output is now 1.4 s. Accuracy still starts at 1.25 s: nine
missing outputs per slot remain counted. Cold-start first MultiView output is
366.67 ms. Camera-stall Degraded/Lost transitions are 83.33/300.00 ms after the
last observation; explicit held output is Degraded at the 80 ms nearest-window
boundary. Recovery after actual observation return is 313.33 ms, including
acquisition. The old sub-100 ms recovery expectation is deliberately replaced
by this hysteresis.

Against the baseline, the largest positive position-p95 difference among the
existing roles is +2.47 mm (foot-lift-2, left foot); largest rotation-p95
difference is +0.715 degrees (frame-flood, left foot). Walking-4 Hip p95 is
unchanged; foot p95 changes from 35.33/34.96 to 36.52/34.87 mm. These are
deterministic differences, not claimed measurement noise. The nine startup
outputs removed by sending hysteresis change nearest-rank quantiles; bounded
body-relative holds and reappearance blending also change gap/recovery samples.
Existing synthetic position/rotation regression bounds still pass. Per-frame
baseline traces were not retained, so the exact contribution of each policy
change to these small aggregate differences is unverified.

Walking-4 true-still jitter remains 13.21/11.02 mm, above the 10 mm design
target. Existing faults are still injected and independently diagnosed. The new
seated/occluded fixtures do not claim to reconstruct or send invisible legs.

## CPU and allocation checks

Release `step_into`, four synthetic cameras, 25 joints, 100 warmup steps and
2,000 measured steps: p95 **0.2489 ms**. The suite's four-camera p95 values
remain below 0.3 ms on this run. This excludes camera capture, inference,
transport and output sending. Local scheduling and competing work affect wall
time. The test-only thread-local allocator observed **zero heap allocations**
over 180 `step_into` calls after setup, including complete-to-upper-body
occlusion. No hardware/GPU/VRChat concurrency claim follows from either check.

## Reproduce

Validation completed: workspace format check; warnings-denied Clippy for core,
body-fusion, eval and synthetic-input; 109 passing tests with three diagnostic
tests ignored by the ordinary test command; the timing test explicitly passed;
all 27 release-suite fixtures completed; desktop offline `cargo check` passed.

Public API additions are `TrackingMode::Inferred`, completion/acquisition/recovery
settings on `FusionConfig`, joint/region coverage on `FusionStats`, and the
`RegionCoverage` value type. `TrackerPose` and `JointPose` fields are unchanged.
The returned tracker vector has eight stable slots; callers must skip Lost.

```powershell
$env:CARGO_NET_OFFLINE = 'true'
$env:CARGO_PROFILE_DEV_DEBUG = '0'
$env:CARGO_PROFILE_TEST_DEBUG = '0'
$env:CARGO_PROFILE_RELEASE_DEBUG = '0'
$env:CARGO_INCREMENTAL = '0'
cargo fmt --all -- --check
cargo clippy -p mocap-core -p mocap-body-fusion -p mocap-eval -p mocap-synthetic-input --all-targets --locked --offline -- -D warnings
cargo test -p mocap-core -p mocap-body-fusion -p mocap-eval -p mocap-synthetic-input --locked --offline
cargo test -p mocap-body-fusion --release --locked --offline timing_four_cameras -- --ignored --nocapture
cargo run -p mocap-eval --release --locked --offline -- suite
cargo check -p mocap-desktop --locked --offline
```

Real cameras, controller/HMD offsets, headset recentering, hidden-body motion,
physical anatomy, GPU load, OSC reception, VRChat IK, packet auditing and
two-hour stability remain unverified. A single camera cannot observe arbitrary
depth; learned/default segment lengths and IK poles do not resolve every pose.
