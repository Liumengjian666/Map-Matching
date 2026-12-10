# M8-R3 Sampling Protocol

## Frozen inputs and execution

This comparison uses the M8-R2 inherited experiment commit `d219e7ed68d3945e7f9c43cdf9e43b2c3dc91b3e` and the same M8 runner for all arms. The runner used for R3 is identified by its SHA-256 in each dataset's `input.sha256`; the current executable hash is `418baccb863ad646b4e79c3705c79079ea85ee0c813e105e16c65fac192d1dc1`.

FusionPortable uses the complete 5,726-scan Corridor input, frozen Leica NDT map, and official reference. Boreas uses all 8,866 scans from the cached spring sequence, the frozen winter map, and the shared reference trajectory. Neither sequence is cropped, reset from reference, reinitialized at a batch boundary, nor post-aligned by algorithm. The online runner receives only causal IMU and scan data. References are read only by the offline evaluator.

Arms run serially in this order: full NDT (`A`), frozen M1 at 50% (`M1`), fixed-budget random seeds 7, 19, and 31, one-pass fixed voxel sampling (`voxel`), and the inherited RMS sampler (`RMS`). Input, map, initial state, executable, compiler, environment, NDT/UKF settings, and thread settings are held constant. The RMS parameter is frozen at `M8_RMS_LAMBDA=0.00110413833`; no localization result is used to tune sampling parameters. Random sampling retains `floor(N/2)` points. Voxel and RMS arms report their actual point counts rather than being silently rescaled after seeing accuracy.

Each arm writes the full per-scan pose, state, association/support diagnostics, selection timing, optimizer timing, loading timing, RSS samples, and process-level `/usr/bin/time -v` record. The harness rejects a scan-count mismatch, a changed input/map/reference/runner manifest, a nonzero exit status, or an incomplete trajectory before accepting an arm. Asset waiting is disabled for timing (`M8_INPUT_WAIT_S=0`); the earlier Boreas download wait is excluded.

## Metrics and decision rules

FusionPortable is evaluated on the same 4,404 strict map-related reference pairs for every arm (76.9% of the full scan sequence); these references are map-related and coverage is incomplete. Boreas is evaluated on all 8,866 shared position-reference samples. ATE is absolute in the frozen shared frame; no per-arm trajectory alignment is applied. RPE uses paired 1 s relative motion and reports both position-only and SE(3) translation components.

A severe error event is a consecutive interval with position error above 0.5 m lasting at least 1 s. Boreas absolute reliability and relative-to-A noninferiority are reported separately. The frozen gates are: at least 50% fewer actual matching points for M1; ATE and RPE increase no more than 5% versus full NDT; core median time decrease at least 30%; no new severe event and no increase in existing severe-event duration. Against the strongest qualified same-budget sampler, require either at least 20% improvement in localization or actual terminal-match fidelity at no more than 5% added cost, or at least 20% lower core cost with ATE/RPE increases no more than 5%. These thresholds are not relaxed for dataset count.

IILABS is inherited from the complete seven-arm M8-R2 comparison and remains an exposed, known-start OptiTrack-conditioned evaluation, not a blind test. FusionPortable and Boreas are reported independently; metrics are not pooled across datasets.

## Reproduction

From `/home/jian/m8_full_ws`, after the frozen inputs are present, run the following single-line commands serially:

```bash
bash docs/m8_full/run_sampling_suite.sh FusionPortable /home/jian/m8_full_ws/run/fp_complete /home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd /home/jian/p64_r3_q11_r5_ws/run/assets/official_corridor_day.txt /media/jian/HIKVISION/M8_R3_FusionPortable
```

```bash
bash docs/m8_full/run_sampling_suite.sh Boreas /media/jian/HIKVISION/M8_Boreas_Full/replay /media/jian/HIKVISION/M8_Boreas_Full/replay/map.pcd /home/jian/m8_supplement_ws/run/asset_probes/boreas-2021-04-08-12-44_lidar_poses.csv /media/jian/HIKVISION/M8_R3_Boreas
```

The complete run artifacts remain outside the repository on the data disk; the committed delivery includes compact per-scan trajectories, metrics, input manifests, plots, and the exact runner/commands.
