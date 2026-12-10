# Cross-dataset evidence and M1 decision

## Comparison scope

Seven arms are present for each of IILABS (inherited M8-R2), FusionPortable Corridor, and Boreas: full NDT A; frozen 50% M1; random seeds 7/19/31; one-pass voxel; RMS. The current M8 runner produced the full FusionPortable and Boreas comparisons serially with matched compiler, map, input, initialization, thread configuration, and no reference-driven resets. IILABS is reused, not rerun.

| Dataset | M1 points reduced | M1 ATE Δ vs A | M1 RPE Δ vs A | M1 core-median Δ vs A | Same-budget result |
|---|---:|---:|---:|---:|---|
| IILABS | 50.002% | +0.118% | +0.571% | −33.59% | Random and voxel cheaper; no ≥20% accuracy/fidelity advantage established across the inherited run |
| FusionPortable | 50.001% | +0.095% | +0.094% | −15.30% | Random 19 costs 31.28% less core time than M1; its ATE/RPE remain within +0.4%/+1.4% of A |
| Boreas | 50.000% | −0.034% | −0.097% | +59.29% | Random 19 costs 61.82% less core time than M1, with ATE/RPE slightly better than A |

## Dataset-specific interpretation

- **IILABS, small indoor normal windows:** M1 has credible compute reduction against full NDT with nearly unchanged trajectory error. The matched random and voxel samplers are faster. This is evidence for a useful engineering option on this exposed normal workload, not independent anti-degeneracy evidence.
- **FusionPortable, repeated corridor:** M1 maintains almost the same full-run errors as A and improves six-frame local optimizer fidelity, but selection plus map queries leave a modest core saving. Random selection has similar continuous accuracy at lower cost. The official Leica reference is map-related and only 76.9% of scans have strict pairs.
- **Boreas, large urban maps:** M1's expensive information calculation and extra queries dominate. It retains ATE/RPE but is slower than full NDT and substantially slower than random at the same count. The two serious late errors remain. RMS is far below M1's point budget and therefore cannot establish equal-budget superiority.

## Fixed local fidelity versus full tracking

The 12-frame preregistered mechanism set contains six temporal strata from each of FusionPortable and Boreas. At the exact shared A causal prediction pose, M1's median translation difference between its optimizer terminal and the full-cloud terminal is 0.403 mm (FusionPortable) and 0.704 mm (Boreas); matched random is 2.850 mm and 2.112 mm. M1 also has smaller weak-axis profile reward error and gradient direction error in these fixed diagnostics. This establishes local fidelity to the full-cloud objective on these frames. It does **not** establish full-cloud NDT as ground truth, predict correct candidate ranking, or show a gain in the already-running closed-loop trajectory. The full-run accuracy deltas remain around zero, while M1 selection is materially more expensive than random.

The observed mismatch between fixed-pose fidelity and continuous system benefit is consistent with objective preservation being only one component: downstream map association, filter propagation and later scan states govern the trajectory. This dataset comparison does not isolate a causal UKF effect, so that explanation remains a mechanism interpretation rather than a proven causal attribution.

## Final contribution assessment

The frozen M1 method is an effective normal-scene point-reduction mechanism in IILABS and preserves full-NDT terminal behavior on the small preregistered diagnostic set. Across the three available datasets it does not beat mature/random alternatives on the required equal-budget precision-cost criterion. Its independent algorithmic paper contribution is therefore **NO-GO on current evidence**. Retain it as an engineering module with a bounded application claim, and do not describe it as a general anti-degeneracy advance. No new algorithm is proposed in this round.
