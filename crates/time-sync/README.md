# Clock synchronization

`TimeSyncEstimator::observe` accepts a completed four-timestamp exchange on an
authenticated connection. The caller supplies the locally recorded `t4`; this
crate performs no networking, recording, or logging.

- Offset is host-minus-device: `((t1 - t2) + (t4 - t3)) / 2`.
- Nominal RTT is `(t4 - t1) - (t3 - t2)`. Negative or excessive RTT and reversed
  timestamps are rejected using overflow-safe arithmetic.
- Defaults keep 128 samples, select the lowest RTT quartile (at least four), and
  fit an affine mapping with the median of pairwise slopes and median intercept.
  Equal-RTT samples prefer the latest exchanges.
- Lock requires eight selected samples spanning two seconds. Drift above
  500 ppm, uncertainty above 20 ms, or an update older than ten seconds is
  unreliable. Insufficient evidence is converging; no evidence is unsynced.
- Uncertainty includes the largest selected half-RTT, maximum selected residual,
  a small device-processing drift allowance, floating-point rounding, and drift
  allowance for convergence, extrapolation, and age. It is always positive.
  It assumes locally affine clocks within the accepted drift range; arbitrary
  future clock jumps cannot be bounded from previous measurements.
- Device time moving backward, or a step inconsistent with elapsed host time
  beyond the default 250 ms threshold plus delay/drift allowances, emits
  `ClockEvent::Reset`. Reordered exchanges are rejected. Calls should be made in
  host send/receive order; only completed exchanges are accepted.

Use `ClockEstimate::quality` when choosing fusion inputs. `ClockMapping` itself
has no quality field, so passing a mapping alone does not convey readiness.
Read `estimate(clock, now)` to age an existing mapping. Remove retired clocks
with `reset(clock)` so connection churn cannot retain unused histories.

`MediaTimelineEstimator` independently fits media seconds to device nanoseconds.
Its measurement uncertainty is supplied by the caller. `compose` adds its
uncertainty to the host mapping after scaling to host units. On a host/device
clock reset or reconnect, clear the dependent media estimator and frame histories
too. Media seeks and restarts emit their own reset event. Device correspondences
must be monotonic; a device clock restart requires explicit invalidation first.

`FrameTimeEstimator` maps `FrameTimestamp` to `HostTime`, checks clock ids and
mapping freshness, and adds source, mapping, age, and timestamp-kind uncertainty.
Media timestamps in the wire format use nanoseconds; `seconds_to_nanos` validates
browser media seconds. Presentation timestamps use the device monotonic timeline.
Default kind budgets are sensor 1 ms, driver 10 ms, media 33 ms, presentation
50 ms, and unknown/arrival 1 s. They are configurable policy estimates, not
hardware measurements. Arrival uses the local receive instant without a mapping;
arrival/unknown set `latency_unknown`, because unknown latency has no finite
guaranteed bound. Media and presentation times are **not exposure times**.

Synthetic unit tests validate offset, drift, asymmetric delay error coverage,
jitter, outliers, resets, independent clocks, invalid inputs, and uncertainty
composition. Camera exposure, browser timing, and transport behavior on real
hardware remain unverified.
