# Numeric diagnostics

These collectors operate in memory. They provide no file recording, upload,
network connection, frame storage, or pose storage.

`Histogram` has 65 fixed integer log buckets. Its p50/p95/p99 values are
nearest-rank bucket upper bounds, capped at the observed maximum; resolution is
at most a factor of two. Count, min, max, and arithmetic mean are also available.
Zero-count distributions have zero summaries. Latency values use nanoseconds.

`Counter` saturates rather than wrapping. `RateMeter` counts events in
`(now - window, now]`, divided by the entire window in seconds. The default is
one second, so startup includes the unfilled interval as idle time. Duplicate
timestamps count distinct events. Reversed host time and capacity exhaustion
are rejected explicitly; at most 65,536 timestamps are held in one rate meter.

`StageLatency` keeps separate per-camera distributions:

| Stage | Start | End |
| --- | --- | --- |
| CaptureToInference | Available frame timestamp | Inference start |
| Inference | Inference start | Inference completion |
| Network | Send on the mapped host clock | Local receive |
| Fusion | Fusion start | Fusion completion |
| OscSend | OSC send start | Local send completion |

All endpoints must be on the host clock. Clock mapping uncertainty is separate
from these measured intervals. Capture-to-inference using media or presentation
time is a pipeline interval, not exposure latency. Network timing requires a
clock mapping of the sender timestamp. Asynchronous intervals may overlap;
adding quantiles from separate stage histograms does not establish E2E latency.
`record_sensor_to_osc` rejects every non-sensor timestamp kind; even accepted
sensor intervals still require camera timing validation before E2E claims.
Downstream IK, rendering, and display latency are outside OSC-send measurements.

`CameraMetrics` groups capture and inference rates, drop/rejection counts, and
stage latencies. `Metrics` indexes those collectors by `CameraKey` and keeps
output rate separate from observation fps. `remove_camera` releases retired
camera history. Clock summaries may be supplied in `MetricsSnapshot::clocks`.

`MetricsSnapshot` and its nested structures have a closed serde schema containing
only numeric measurements, numeric ids, and fixed clock-health enum variants.
There are no arbitrary string fields, extension maps, coordinates, images,
names, addresses, or secrets. Every floating-point field rejects non-finite
values during serialization, including direct `serde_json::to_string` calls;
invalid numeric values cannot silently become JSON null. Serialization field
names and enum spellings are fixed vocabulary, not user input.

Synthetic tests validate quantiles, overflow boundaries, rates, individual
stages, rejection of unsupported exposure claims, and JSON value restrictions.
No camera, transport, OSC receiver, or performance target was hardware-verified.
