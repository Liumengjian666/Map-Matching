# Boreas GICP exact no-pair broad-phase

The full Boreas GICP run reached a state where the predicted source scan and
the frozen target map are provably farther apart than the unchanged PCL GICP
maximum correspondence distance of 1 m. At those poses, the original PCL path
still constructs covariance data and performs nearest-neighbor queries, even
though no correspondence can pass its distance gate.

The optional `gicp_exact_aabb.cpp` implementation adds a conservative broad
phase before that work. It transforms the eight corners of the source scan's
axis-aligned bounding box by the current causal prediction, then computes the
minimum Euclidean distance between that enclosing box and the fixed target
map's axis-aligned bounding box. The box distance is a lower bound on every
source-target point distance. The broad phase rejects only when that lower
bound is strictly greater than `getMaxCorrespondenceDistance()`.

On rejection, it reproduces the PCL no-correspondence outcome used by this
runner: `hasConverged() == false`, zero iterations, final transform equal to
the initial guess, and transformed output at that guess. The existing
`decision_hook` therefore rejects the map observation and the UKF performs
only its already scheduled IMU prediction. If the boxes can be within 1 m,
the original PCL GICP implementation runs unchanged. The check is recomputed
from each current scan and prediction; it does not assume later scans remain
off-map.

The standalone contract test compares the guarded implementation with stock
PCL GICP on both an overlapping case and a separated no-pair case. It passed
with identical convergence state, final transform, and aligned output.

The complete 8,866-scan Boreas rerun also completed with exit code 0. On the
overlap with the archived unguarded attempt (frames 0–1350), convergence and
support flags, update decisions, and all prediction/NDT/UKF 4x4 matrices were
identical; there were zero mismatches and zero matrix difference. Both runs
first failed convergence at frame 1118 and last accepted a map update at frame
1117. The exact AABB rejection first occurred at frame 1267. From frames
1267–1350, per-frame median time changed from 19.340 s to 23.1 ms. The complete
trajectory then continued in source order without resetting state. The full
GICP run updated the map on 1118/8866 scans, first exceeded the severe-error
threshold at 27.481 s, and accumulated 891.859 s of severe error. Its full-run
ATE RMSE is therefore a failure trajectory, not an accuracy result for a
tracked localization system. The complete run metrics and exact overlap
comparison are archived in the report, results.json and
GICP_GUARD_EQUIVALENCE.csv. Source hashes are in GICP_BUILD_SHA256.txt.

The earlier unguarded PCL run stopped after frame 1350 because its no-update
frames had become prohibitively slow. That partial record and its separate
receipt are retained at the external experiment cache; it is not counted as a
complete baseline.

Build the guarded baseline with:

```bash
M8_GICP_EXACT_AABB_GUARD=1 bash docs/m8_full/build.sh
```

This is a runtime broad-phase for completing a frozen baseline, not a change
to the GICP objective, parameters, correspondence radius, or observation
admission rule.
