# ADR 0014: additive face and hand observations

Date: 2026-11-14. Status: accepted for implementation; real accuracy unverified.

Body joints remain unchanged. Optional detail IDs 0..20 and 21..41 represent the
person's anatomical left and right hands (21 points each); IDs 42..50 select eye
corners, mouth corners, nose bridge/tip and chin. All observations use the same
unmirrored, distorted, pixel-centre source-image coordinates as body joints.
Wire frames allow at most 51 unique detail IDs. Old senders/manifests omit details.
VRChat OSC behavior and body/calibration admission do not depend on these points.

RTMW's COCO-WholeBody hand blocks are 91..111 (left) and 112..132 (right).
Face indices follow iBUG-300W with the 23-point body/foot offset. The anatomical
mapping is explicit in the manifest; display mirroring never exchanges identities.
Source: [COCO-WholeBody dataset definition](https://github.com/open-mmlab/mmpose/blob/main/configs/_base_/datasets/coco_wholebody.py).

Hands occupy few pixels in the 256x192 whole-body tensor. An optional RTMPose-m
hand5 SimCC graph refines square hand crops with 1.25 padding and temporal ROI
smoothing. Both hands are batched when the session declares dynamic batch.
Per-hand mean-score comparison retains RTMW when refinement does not improve it.
Scores are model-specific; this comparison is a heuristic requiring real validation.

The [asset table](../../models/artifacts.json) pins source URLs, hashes and sizes:
RTMW archive 120,002,068 bytes / ONNX 128,976,616 bytes; hand5 archive
51,270,352 bytes / ONNX 55,080,248 bytes. The hand archive comes from the
RTMPose ONNX SDK release under download.openmmlab.com (exact URL in that table),
without redirects. The real hand graph declares [batch,3,256,256], despite the
archive pipeline's 192x256 preprocessing declaration. Session metadata must match
the pinned manifest. RGB normalization uses the archive's mean/std; SimCC bins
decode through the existing source-image affine.

The hand session uses the same observed-provider probe and CPU-only fallback
rejection as body sessions. Missing or rejected hand assets disable only hand
refinement and surface availability status. No frames or coordinates are logged,
recorded or uploaded. Assets remain excluded from git. Training-data terms and
weight redistribution remain unverified. Real camera/GPU finger accuracy,
head orientation accuracy, performance and occlusion behavior are unverified.
