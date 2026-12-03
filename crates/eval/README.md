# Synthetic replay evaluation

Every output states **synthetic data — not a real-world accuracy measurement**.
This crate opens no sockets, creates no transport, records no images or audio,
and calls only the coordinate conversion module of the output bridge.

Run all fixtures (PowerShell):

```powershell
cargo run -p mocap-eval --release --offline -- suite
```

Run one fixture with its subcommand, for example `standing-4`, `camera-stall`,
`nan-frames` or `load-32`. `--help` lists all 27 names. `--no-protocol` skips
protobuf round trips but retains typed validation and stateful guards, including
NaN rejection. JSON goes to stdout; a Markdown summary table goes to stderr.
There is no automatic file output.

`head-hand` runs a separate direct-fusion detail sweep: 1/2/4 calibrated cameras,
with and without a fresh synthetic VR head, plus hand-side swap and face/hand
dropout windows. It reports head quaternion error p50/p95, left/right fingertip
position and finger flexion-angle errors, availability counts, and paired
four-camera step timing with detail vectors cleared/intact. It uses a moving
analytic head and articulated hands with independent detail noise. These
fixtures bypass protocol/lifecycle integration; the ordinary `suite` retains
that coverage. All errors are absolute in the fixed synthetic world. Missing
estimates are counted separately, and held estimates remain in the errors.
Wrist-relative tip errors are additional diagnostics that subtract each hand's
own predicted/true wrist without fitting rotation or scale. Absolute world errors
remain reported alongside them.
`head-hand` takes no options. See [measured detail results](reports/head-hand.md).

`hand-sweep` separately compares 1/2/4 cameras at 3 m/720p, 2 m/1080p and
1 m/1080p, with an assumed crop-refined hand noise of 1.5 full-image pixels.
It records projected truth hand spans and per-finger total curl error and missing
counts. Geometric curl sums MCP/PIP/DIP unsigned 3D bends, referencing the palm direction
from wrist to middle MCP; thumb uses wrist to CMC and its MCP/IP bends. This is
a geometric proxy: the base bend includes abduction and is not signed sagittal
flexion or the fitter's angle sum. The same body-center
camera aim is used; close views may crop the head/body. Detector refinement,
anatomy variation, opaque occlusion and real camera accuracy remain unverified.

The library exposes `scenario`, `evaluate`, `evaluate_suite`,
`evaluate_head_hand_suite`, `evaluate_hand_sweep`, `EvalOptions` and
serializable report types. `EvalOptions.fixed_transform` is specified before
replay; the default is identity in the shared internal metre frame. There is no
scale fitting, per-frame alignment, root-relative error or Procrustes fit.
`EvalOptions.fusion_config` permits explicit policy ablations; the saved release
suite uses `FusionConfig::default()`.

## Processing and fixtures

Replay uses the synthetic-input chronological iterator. Each device has separate
session/sequence/rate/time guards. Raw corrupt fields are encoded in protobuf and
rejected before reaching fusion. Remote frame times are reconstructed by the real
time-sync estimator from simulated four-timestamp exchanges; the fixture's exact
clock mapping is used only to generate remote exchange timestamps. Frame timestamp
provenance and positive uncertainty are passed through the frame time estimator.
An injected nonsynchronised timestamp is preserved through this mapping.

Registered cameras traverse authorization, warmup, sync, calibration and validation
before contributing. Reconnect changes session and epoch, discards its own guards
and history, reconverges the clock, and repeats validation. Clock-ID changes also
remove the affected history and force validation. Other cameras remain intact.
Initial clocks have synthetic pre-session warmup; new clocks take at least two
seconds to lock. Synthetic calibration metadata is numerically valid; independent
calibration-quality validation is outside this evaluation chain. Bad calibration
is intentionally passed to fusion so its actual robustness is observable.

Registry weights update participation through `BodyFusion::set_camera_weight`
without clearing history or modifying raw detection scores. Fusion additionally
applies its own camera ramp. Buffered detections retain their raw confidence.
Repeated `set_camera` calls would erase history and are avoided.

Fusion runs at 60 Hz with its default configuration and fixed four-view selection
limit. Each returned pose crosses internal -> Unity Euler -> internal conversion
before the fixed transform and comparison. The two-camera fixture uses adjacent
90-degree views, avoiding the degenerate opposite-ray baseline of a two-point ring.
All cameras have 1 px Gaussian noise, 30 Hz observations, 20 ms delivery latency,
and independent clock offsets/drifts. The 32-input load includes one disconnection
and revalidation, and measures registry eligibility separately from per-joint views.
It does not establish support for 32 physical cameras.
The fixtures also include the default synthetic HMD/wrist feed; its HMD offset
differs from fusion's default anatomical prior. The monocular fixture therefore
tests depth-prior robustness as well as image noise, and remains Degraded.

`seated-upper-body-1cam`, `seated-upper-body-2cam` and `occluded-legs` omit every
hip/leg/foot observation for the entire replay. The seated fixtures lower the
pelvis and move the feet forward analytically. They assess connected torso
completion and deliberate omission of hidden knees/feet, not leg reconstruction.
`walking-1/2/3/4` use successively longer prefixes of the same four-camera rig,
with identical noise settings, seed and motion. The full-body walking case also
exposes weak initial monocular depth when the initial foot is lifted.

The `completion` report field measures availability and position errors for all
eight tracker slots; Chest truth is the shoulder midpoint, knees/elbows use the
corresponding exact joints, and Hip/feet retain their established attachment.
It compares the common internal frame without fitting. Mode indices are
MultiView/Monocular/Predicted/Inferred; the original `mode_samples` indices are
preserved and Inferred is appended. Extra-slot metrics include every non-Lost
quality and never substitute zero errors for omitted slots.

The existing 1.25 s accuracy window remains unchanged. Fusion starts at 1.1 s
and the new 0.3 s send gate deliberately produces nine Lost samples at the start
of ordinary fixtures. These remain counted, rather than being removed by a
longer warmup. Stall recovery likewise includes acquisition delay. Results and
baseline differences are in [completion-comparison.md](reports/completion-comparison.md).

## Metric definitions

- Position: Euclidean absolute error, separately for hip and both foot trackers;
  mean and nearest-rank p95 in mm. The foot reference is the midpoint of heel
  and the mean of the three toe points, as defined by fusion's output origin.
  This is the fixture's fixed local attachment `[0, -0.04, -0.03] * height`
  applied to its ankle pose, chosen before replay with no fit. Reports additionally
  retain error against the generator's native ankle-origin tracker, exposing the
  approximately 87.5 mm origin mismatch for a 1.75 m standing subject.
- Hip and foot rotation: quaternion geodesic angle against fixed tracker-local axes
  (+X right, +Y up, -Z forward), mean/p95 in degrees. Low rotation quality is not
  used to silently discard a difficult angle.
- Jitter: distance to the estimated mean centre of each truly still interval of
  at least 0.5 s; report the worst interval p95. Movement is identified by truth,
  not fusion's contact flags. Lost/missing output breaks the interval.
- Slide: maximum horizontal trajectory diameter within full, truly planted,
  truly still 10 s windows; shorter, moving, airborne or interrupted intervals
  are `null`, never assigned zero.
- Fusion step: wall-clock time for `step_into` only, excluding generation,
  protocol, registry, metrics and coordinate conversion. The output loop starts
  after 1.1 s of declared lifecycle warmup; startup before 1.25 s is excluded from
  accuracy and timing. `cold-start` deliberately starts the loop immediately to
  exercise immediate initialization. First non-Lost multi-view output times are
  collected before the accuracy warmup, making startup recovery visible. OS scheduling and competing processes
  affect these machine-specific values.
- Degraded/Lost: elapsed time since the last contributing observation, sampled
  at 60 Hz, against 100/300 ms thresholds. The all-camera stall is [2, 3) s.
- Recovery: time since the first actually delivered observation after that stall
  to Good, non-Predicted output within 80 mm. Reconnect requires new validation
  and is kept separate from known-placement recovery.
- Join/leave jump: maximum consecutive tracker displacement during the second
  following a lifecycle event. Revalidation start and actual validated join are
  separate events; `observed_window_s` exposes truncation at the replay end.
  Natural movement is included, so fixtures use
  standing for reconnect/load. Missing output is not compared across the gap.

Reports include sample counts, missing/Lost counts, modes, registry count samples,
guard rejection counts, fusion rejection/swap counts, and reproducing issue text.
Per-camera diagnostics use fixture ordinals, without device identifiers. Frame
injection counts expose changed calibrations/timestamps and wire rejection;
fusion counters expose unavailable estimates, score/validation/consensus rejection,
swaps, selected and contributing views. Joint-view counters include reused
buffered frames. `settled_fault_window` measures [fault start + 100 ms, fault end)
for all cameras, after old healthy frames have expired from the nearest-frame gate.
Corrupt geometry/person/timing fixtures are compared against a second replay that
excludes the affected camera only during its fault exposure interval, preserving
the same seeded observations for other cameras. Faulty data is never credited as
improving accuracy. A worsening mean over 20 mm is reported as a fusion issue;
it is never fixed by hiding bad samples. Known limitations are reflected in the synthetic evaluation reports.

Hardware accuracy, exposure-to-OSC latency, GPU inference, concurrent VRChat load,
two-hour stability, WAN packet audit and physical devices remain unverified.
