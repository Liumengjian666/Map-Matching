# Data flow and arm contract

IMU propagation and original NDT run for each prepared, time-stamped LiDAR scan. The R2 gate uses the native innovation or weak eigenvalue condition to decide when to enter search. The strong solve and the weak grid use the full native NDT source. H0 keeps the R2 chart and bounds. H1 expands rotation-dominated grids from the causal innovation with a 1.65 m-equivalent cap. H2 also evaluates four probes on the second information direction around the two high-score slots. A rotation of one radian corresponds to 5 m in the chart.

The higher-density map is precomputed at a frozen view into an immutable ROI cache. A persistent UNIX worker queries its spatial indexes. Query PCA, FPFH, annular base surface and signed residual are estimated from the scan each time. Correspondences require descriptor, normal and signed-detail compatibility. One observation contributes at most one score per 32 cm source block. The worker returns a single candidate only when support spans at least four blocks and the best score exceeds 110% of the strongest distinct basin score. All D arms use the same candidate bank and source pool.

| Continuous arm | Path |
|---|---|
| A | Original NDT |
| B | Frozen R2 subspace |
| C | Frozen R2 full FPFH |
| D | R3 full physical signatures |
| E | D with equal-count voxel sampling |
| F | D with equal-count matched spatial random sampling |
| G | D with direction-based selection aligned with point-plane residual |
| H | G with bounded disjoint-observation joint refinement |
| I | Existing event-triggered full point-plane ICP |

R2-style cached broad FPFH is an optional, separately logged controlled W1 fallback. It reuses the corresponding D–H policy and logs its own evidence family. It is disabled in the main natural run. The C++ hook either uses a finite, bounded worker result or returns the candidate/native fallback. The existing UKF applies one correction at each scan epoch.

In the fixed trial, R0 selects with weighted squared projected normal sensitivity and fits Cartesian residual. R1 uses both point-plane selection and point-plane residual. R2 uses weighted Euclidean derivative norm and Cartesian residual. R3 uses all certified signatures and the plane residual. The same correspondence-quality weights enter selection and the clipped objective where specified. Local capped optimization is evaluated along the exact SE(3) chart and is not a global minimum guarantee. J0 retains the slot. J1 uses localized right perturbation and the R2-style point distance on the new pairs. J2 uses complete local point-plane refinement. For J3, strong and weak residuals independently constrain their stated chart components. J4 jointly fits both groups with bounded updates and common pose. Source IDs that support one residual group are excluded from the other. Groups can still have spatially correlated measurements.
