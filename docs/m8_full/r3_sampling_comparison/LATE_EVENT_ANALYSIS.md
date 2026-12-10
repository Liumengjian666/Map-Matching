# Boreas late-error and mechanism analysis

## Frozen event definition and complete sequence

The full spring sequence is retained: all 8,866 scans, including all data after 908 s. A severe event is position error above 0.5 m for at least 1 s. No method uses reference data online, resets from reference, or drops late scans.

| Method | Event 1 (s) | Event 2 (s) | Total severe duration |
|---|---|---|---:|
| A, M1, Random7, Random19, Random31 | 908.036621–909.489380 | 909.903686–919.340332 | 10.889405 s |
| Voxel | 907.933105–909.489380 | 909.903686–919.340332 | 10.992921 s |
| RMS | 907.933105–909.489380 | 910.214843–919.340332 | 10.681764 s |

Voxel adds 0.103516 s to the total event duration relative to A. RMS reduces it by only 0.207641 s (about 1.91%), below the registered 20% improvement target; RMS is also not equal-budget and is slower in core median than A.

## What the late trace shows

There are 187 scans at or after 900 s in the diagnostic trace. For A, across that interval, mean position error is 0.5175 m at IMU prediction, 0.5115 m at the NDT pose and 0.5118 m after the UKF state update. In 910–920 s, the corresponding means are 0.5821 m, 0.5778 m and 0.5781 m. Thus the matcher produces a small improvement in the measured error on average, but the final state remains in the same large-error regime; this is not evidence that NDT restored the correct place.

The late valid-support fraction is high for the full map (A mean 0.9929) and approximately half for M1/random (about 0.4964), consistent with their point budgets. M1's late median NDT time is lower than A's, but its selection and map-query cost dominates the full core runtime. No sampler removes the common two-event failure. This pattern is inconsistent with a simple “too few valid points” explanation for the shared late drift; repetitive/incorrectly informative association or propagated state error remains plausible, but this experiment does not distinguish those causes conclusively.

## Required figure

`Boreas_error_full.png` shows the full error series for every arm. `Boreas_late_stage_errors.png` compares prediction, NDT and final-state error in the late trace. Event boundaries are also tabulated in `BOREAS_SEVERE_EVENTS.csv`; source values for each traced scan are preserved in `BOREAS_LATE_EVENT_TRACE.csv`.

The main inference is limited: point reduction neither introduces a new M1 severe event nor cures the inherited late failure. Boreas remains an absolute reliability failure for every method here, even where relative ATE/RPE changes are small.
