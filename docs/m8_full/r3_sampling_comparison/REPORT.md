# M8-R3 multi-dataset sampling comparison

## Decision summary

The full frozen seven-arm comparison is complete for IILABS, FusionPortable Corridor, and Boreas: 21 complete method/dataset runs are represented in `FULL_SAMPLING_RESULTS.csv`. No method used reference data online, no test trajectory was reset from reference, and no trajectory was aligned per method.

**M1 does not meet the cross-dataset equal-budget advantage gate.** It halves the NDT input and is nearly non-inferior to full NDT on all three exposed datasets, but its selection cost removes the speed benefit on FusionPortable and reverses it on Boreas. At matched point count, three-seed random selection is faster on all three. Fixed-pose diagnostics show M1 preserves the full-cloud local optimizer terminal better than random/voxel on 12 preregistered frames, but that local fidelity did not become a continuous tracking accuracy or runtime advantage.

This is a **NO-GO for claiming M1 as an independently superior sampling contribution on the current evidence**. It is not a verdict that the broader localization research direction is disproven. The comparison does not establish a cross-dataset anti-degeneracy advantage; Boreas retains its severe-error events for every arm.

## Frozen comparison results

| Dataset | M1 vs full NDT: points | ATE RMSE | 1 s RPE | Core median | Severe events | M1 gate |
|---|---:|---:|---:|---:|---:|---|
| IILABS, 910 scans | −50.00% | +0.12% | +0.57% | −33.59% | 0 | Pass vs A, exposed normal condition only |
| FusionPortable, 5,726 scans | −50.00% | +0.095% | +0.094% | −15.30% | 0 | Fail: speed reduction below 30% |
| Boreas, 8,866 scans | −50.00% | −0.034% | −0.097% | **+59.29%** | 2, same 10.889 s | Fail: M1 is slower |

The IILABS result is inherited from the prior seven-arm experiment and uses a known-start, OptiTrack-conditioned trajectory; it is not a blind test. FusionPortable has 4,404/5,726 (76.9%) strict reference pairs, and its reference is map-related. Boreas uses the shared IMU-referenced position series. These scopes are not pooled.

At the same approximately 50% point budget, random selection does not show a meaningful accuracy penalty and has lower core median than M1:

| Dataset | M1 core median | Best random core median | Random ATE change vs full NDT | Random RPE change vs full NDT |
|---|---:|---:|---:|---:|
| IILABS | 28.113 ms | 21.784 ms (seed 7) | +1.02% | +5.91% |
| FusionPortable | 36.620 ms | 25.164 ms (seed 19) | +0.39% | +1.36% |
| Boreas | 176.961 ms | 67.568 ms (seed 19) | −0.12% | −0.15% |

Random seeds are shown separately in the CSV; the best-seed row above is descriptive, not a selected deployable policy. Voxel and RMS are not always equal-budget controls. In particular, RMS retains 4,653 points on FusionPortable and 5,678 on Boreas, versus M1's 8,942 and 54,280.

## Main findings

1. **Indoor normal condition:** M1 passes its point, precision and core-median gates relative to full NDT, but random and one-pass voxel are faster. M1 has no demonstrated same-budget advantage over random.
2. **Long corridor:** M1 preserves ATE/RPE closely and cuts input points by half, but saves only 15.3% in core median. Random selection at the same budget is around 30% cheaper than M1 and remains close in full-run error.
3. **City-scale Boreas:** M1 halves point count but adds 107.34 ms median selection time and 65.58 ms mean extra map-query time. Core median rises from 111.10 to 176.96 ms. Random at the same budget is 39.0% faster than full NDT and has nearly identical ATE/RPE. All arms retain two severe events above the frozen 0.5 m/1 s definition.
4. **M1 local fidelity:** On six preregistered frames per outdoor/corridor dataset, M1's median terminal translation delta from full-cloud NDT was 0.403 mm on FusionPortable and 0.704 mm on Boreas; random was 2.850 mm and 2.112 mm. Profile reward error and gradient angle show the same ordering. These are optimizer-fidelity comparisons to full-cloud NDT, not correct-pose labels; they do not establish improved localization.
5. **Late Boreas event:** all methods preserve the same two-event pattern to within the small voxel/RMS duration changes reported. The late trace shows high valid map support while prediction, NDT, and UKF state errors all remain large and close. Point removal is not the cause of, nor a cure for, the shared late drift.

## Gate outcome

- Full seven-arm IILABS/FusionPortable/Boreas comparison: **PASS (execution and artifact completeness)**.
- M1 point reduction and non-inferiority versus A: **PASS on the three available evaluations**, with IILABS/FusionPortable reference qualifications retained.
- M1 ≥30% core-median reduction versus A: **FAIL overall** (passes IILABS only; fails FusionPortable and Boreas).
- No increased Boreas severe-event duration: **PASS for M1**; absolute Boreas reliability remains **FAIL** for all methods.
- M1 advantage versus strongest equal-budget sampling: **FAIL**.
- Independent paper contribution from M1 on these results: **NO-GO**.
- Newer College asset qualification: see `NCD_ASSET_STATUS.md`; this does not change the M1 decision or block the completed comparisons.

The benchmark does not certify a general real-time 10 Hz system: Boreas full-run processing is below input rate for all methods and has large P95/max latency. Full distributions and trajectory files are archived alongside this report.

## Newer College Short auxiliary full-run result

The five official Ouster archive parts were verified and the full chronological 15,301-scan Short sequence was run through native NDT with a frozen official Leica map and causal Ouster IMU. All scans received NDT and EKF acknowledgements; all reported NDT convergence flags were true. The conditional Base-axis evaluation produced NDT position RMSE 0.1775 m (P95 0.2602 m, max 0.6603 m) and 1 s position RPE RMSE 0.0623 m. The EKF-corrected stream paired 15,299/15,301 outputs and yielded RMSE 0.1765 m (P95 0.2582 m, max 0.6541 m). The official registered poses are map-related, and the CSV exporter frame semantics remain conditional; these are not independent-ground-truth claims.

The 1,529.974 s sensor sequence took 4,944.740 s in causal ROS replay (3.094 scans/s), so the full run is not a 10 Hz system pass. NDT kernel alignment median/P95/max was 9.235/13.620/560.606 ms; publish-to-EKF-ack median/P95/max was 56.764/66.624/1,816.686 ms. Full metrics, the complete compact trajectory, the error series and plot are archived as `NCD_FULL_METRICS.json`, `NCD_FULL_TRAJECTORY.csv.gz`, `NCD_FULL_ERROR_TIMESERIES.csv`, `NCD_FULL_ERROR.png` and `NCD_FULL_RUNTIME.csv`.

This auxiliary full NDT run does not change the M1 cross-dataset result: M1 remains **NO-GO as an independently superior sampling contribution** under the registered comparison gates. No new algorithm was developed and M9 was not started.
