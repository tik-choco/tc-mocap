# w-jitter before/after (synthetic only)

Before: before-jitter-suite.json. After: release-suite.json. Same fixtures, seed, faults, 1 px noise, 30 Hz observations, 20 ms delivery and 60 Hz output. Position is fixed-frame error with the fixed heel/toe attachment. Jitter includes settling; no difficult samples are removed. n/a means no qualifying still interval. No hardware accuracy or latency is certified.

| Scenario | Pos p95 before mm (hip/L/R) | Pos p95 after mm (hip/L/R) | Still jitter before mm L/R | Still jitter after mm L/R | Foot rot before deg L/R | Foot rot after deg L/R |
|---|---|---|---|---|---|---|
| standing-2 | 8.04/7.12/9.36 | 8.04/5.74/8.06 | 6.83/6.78 | 5.27/5.14 | 10.11/9.90 | 4.60/4.45 |
| walking-2 | 7.89/36.70/36.66 | 7.89/34.42/36.56 | 33.75/33.47 | 15.14/11.23 | 9.69/9.63 | 7.91/8.30 |
| turning-2 | 8.15/8.54/7.47 | 8.15/7.96/7.38 | n/a/n/a | n/a/n/a | 10.72/10.48 | 5.75/5.34 |
| foot-lift-2 | 7.89/13.98/8.98 | 7.89/12.94/7.49 | 8.09/6.30 | 8.09/5.13 | 9.37/9.87 | 5.38/4.29 |
| jump-2 | 20.69/17.83/17.77 | 20.69/15.51/15.37 | 8.75/8.66 | 7.25/6.42 | 9.52/9.87 | 5.30/4.37 |
| standing-4 | 5.67/5.59/5.47 | 5.67/4.70/4.47 | 4.95/4.36 | 3.63/3.43 | 6.42/6.70 | 2.87/3.29 |
| walking-4 | 5.67/36.76/34.96 | 5.67/35.33/34.96 | 34.21/31.63 | 13.21/11.02 | 6.69/7.69 | 7.35/7.61 |
| turning-4 | 5.62/8.27/5.57 | 5.62/8.19/5.46 | n/a/n/a | n/a/n/a | 6.24/6.98 | 3.50/4.00 |
| foot-lift-4 | 5.67/13.19/5.13 | 5.67/13.19/4.21 | 10.01/4.34 | 10.01/3.38 | 6.27/6.84 | 3.35/3.29 |
| jump-4 | 20.54/17.93/18.54 | 20.54/14.57/15.45 | 6.44/5.48 | 4.49/3.98 | 6.29/6.84 | 3.33/3.41 |
| monocular | 157.44/6.75/6.75 | 54.97/6.75/6.75 | 6.29/6.50 | 6.29/6.50 | 18.60/12.88 | 18.60/12.88 |
| bad-calibration | 5.99/36.76/34.96 | 5.99/35.33/34.96 | 35.37/31.63 | 13.21/12.20 | 6.87/7.69 | 7.92/7.61 |
| unsynchronised | 5.99/36.76/34.96 | 5.99/35.33/34.96 | 35.37/31.63 | 13.20/12.21 | 6.86/7.69 | 8.01/7.61 |
| mirrored-person | 5.67/36.15/34.96 | 5.67/35.15/34.96 | 33.41/31.63 | 13.21/10.73 | 6.91/7.69 | 8.01/7.61 |
| lr-swap | 5.67/36.76/34.96 | 5.67/35.33/34.96 | 34.21/31.63 | 13.21/11.02 | 6.69/7.69 | 7.35/7.61 |
| camera-stall | 5.67/5.73/4.67 | 5.67/4.69/3.98 | 5.48/4.83 | 5.14/4.28 | 6.69/6.62 | 2.71/3.25 |
| reconnect | 6.52/6.04/5.88 | 6.52/4.74/4.84 | 5.49/5.19 | 4.14/4.00 | 7.38/7.61 | 3.56/3.51 |
| clock-reset | 6.24/6.08/5.75 | 6.24/4.74/4.67 | 5.47/5.09 | 4.05/3.92 | 7.09/7.60 | 3.56/3.55 |
| frame-flood | 5.52/5.54/4.46 | 5.52/4.39/3.77 | 5.40/4.35 | 4.29/3.93 | 5.57/7.33 | 4.43/3.77 |
| nan-frames | 5.99/6.08/5.38 | 5.99/4.58/4.49 | 5.44/4.73 | 4.01/3.74 | 6.54/7.02 | 3.23/3.29 |
| load-32 | 5.88/6.30/5.94 | 5.88/5.18/4.92 | 5.08/4.78 | 3.83/3.45 | 6.21/6.57 | 2.66/2.76 |
| cold-start | 5.67/6.62/6.26 | 5.67/5.66/5.35 | 4.98/4.34 | 3.97/3.38 | 6.29/6.84 | 2.80/3.29 |

Every role in all 22 fixtures has equal or lower primary position p95 (comparison tolerance 0.000001 mm for numerical rounding); all missing/Lost sample counts are unchanged. The position filter and prediction horizon are unchanged. Slow slide, lift, seated release, stale-frame, recovery, mode and fault rejection tests pass.

The rotation trade-off is explicit: walking-4 left p95 rises 6.69 -> 7.35 deg, and the corresponding fault variants rise about 1.05-1.14 deg. Geodesic smoothing adds causal angular delay to rapidly varying pitch, while lowering static and turning rotation noise. Right walking rotation falls 7.69 -> 7.61 deg. No rotation-quality samples were discarded; all remain below the 20 deg synthetic comparison target. Monocular foot rotation remains unchanged and low-accuracy.

Walking-2 still jitter improves 33.75/33.47 -> 15.14/11.23 mm; walking-4 34.21/31.63 -> 13.21/11.02 mm. The 10 mm target remains unmet, including the walking fault variants. Foot-lift-4 left jitter remains 10.01 mm. Noiseless walking-4 still jitter is 10.66/10.66 mm after the fix: residual observation age/settling dominates over static noise. See the ablation files.

The existing four-camera benchmark (2000 measured calls to step, including its owned Vec allocation) measured p95 0.4744 ms and passed the stricter 0.5 ms assertion. Final four-camera suite p95 is 0.3304-0.3557 ms; 32-input load is 0.9292 ms. An earlier final-suite capture showed a 3.22 ms cold-start timing outlier; a repeat completed successfully. Accuracy was identical. These timing values are sensitive to machine load and do not imply a deterministic real-time guarantee.

Validation: fmt and clippy -D warnings passed; body-fusion 32 tests, eval 31 tests and 3 chain tests passed. The release settling ablation and explicit benchmark passed. All physical camera/GPU/Quest/phone/VRChat accuracy, arbitrary monocular depth motion, exposure-to-OSC latency, VR rendering concurrency, two-hour stability and packet auditing are unverified. The public BodyFusion API is unchanged.
