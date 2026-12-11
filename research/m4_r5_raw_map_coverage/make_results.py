#!/usr/bin/env python3
"""Assemble the compact M4-R5 gate/results manifest from frozen tables."""
import json
from pathlib import Path
import numpy as np
import pandas as pd

root = Path(__file__).resolve().parents[2]
doc = root / "docs/m4_r5_raw_map_coverage"
summary = pd.read_csv(root / "run/RAW_MAP_COVERAGE_SUMMARY.csv")
layers = pd.read_csv(doc / "RAW_MAP_COVERAGE_BY_LAYER.csv")
loss = pd.read_csv(doc / "COVERAGE_LOSS_ATTRIBUTION.csv")
reference = pd.read_csv(doc / "REFERENCE_POSITION_COUNTERFACTUAL.csv").astype(object)
reference = reference.where(pd.notnull(reference), None)
focus = [2524, 2548, 2557]

frames = []
for frame in [75, 2524, 2548, 2557, 2580, 2605]:
    row = summary[summary.frame == frame].iloc[0]
    cls = layers[layers.frame == frame].set_index("layer_class").points.to_dict()
    frames.append({
        "frame": frame,
        "id_source_points": int(row.source_points),
        "raw_nearest_p50_m": float(row.raw_nearest_p50_m),
        "raw_nearest_p95_m": float(row.raw_nearest_p95_m),
        "source_points_raw_near_010m": int(row.raw_returns_010m),
        "source_points_raw_near_030m": int(row.raw_returns_030m),
        "source_points_with_two_mapping_scans_030m": int(row.raw_two_scan_support_030m),
        "raw_supported_but_no_15cm_representative_030m": int(row.raw_supported_but_no_15cm_rep_030m),
        "certified_no_raw_030m_by_cell_bound": int(row.certified_raw_absent_030m),
        "ndt_legal": int(row.ndt_legal),
        "height_chart_legal": int(row.chart_legal),
        "optimizer_effective": int(row.optimizer_effective_correspondences),
        "classes": {str(k): int(v) for k, v in cls.items()},
    })

loss_rows = []
for frame in focus:
    row = loss[loss.frame == frame].iloc[0]
    loss_rows.append({
        key: int(row[key]) for key in [
            "frame", "neither_points", "no_direct7_leaf", "no_qualifying_plane",
            "normal_distance_fail", "finite_footprint_fail", "raw_near_010m",
            "raw_near_030m", "raw_two_scans_030m", "raw_near_but_rep_over_030m",
            "raw_near_and_rep_within_030m", "certified_no_raw_030m_by_centroid_bound",
            "exact_no_raw_030m",
        ]
    })

result = {
    "task": "M4-R5-RAW-MAPPING-COVERAGE-AND-REPRESENTATION-RECOVERY",
    "plan_version": "V2.17",
    "plan_commit": "27214f34d1ff764809b38d1809aacf76443da980",
    "inherited_experiment_commit": "0c8c7e34da46fffdb3deaa8128720a8f20c04245",
    "status": "COMPLETE_WITH_U_NOT_TRIGGERED",
    "decision": "Shield1 old-map coarse/fine U eligibility fails; preserve map and stop this implementation. Continue original multi-resolution NDT research on already qualified public datasets after controller approval.",
    "gates": {
        "mapping_asset_provenance": "PASS",
        "raw_pointwise_coverage_audit": "PASS",
        "same_state_reason_replay_equivalence": "PASS",
        "map_rebuild_eligibility": "FAIL",
        "map_rebuild": "NOT_TRIGGERED",
        "U_implementation": "BLOCKED_NOT_ELIGIBLE",
        "U_fixed_frame_and_continuous_localization": "BLOCKED_NOT_RUN",
        "cross_dataset_next_experiment_qualification": "PASS_CONDITIONAL",
        "new_algorithm_or_parameter_search": "NOT_RUN",
    },
    "mapping_capture": {
        "path": "/home/jian/shield1_mechanism_ws/run/prefix/capture.bin",
        "sha256": "7609261d2a730c001fe7dddfb0c1eb70c078558114c4001e89f181dfa4e42f37",
        "integrated_mapping_scans": 2400,
        "accepted_integrated_returns": 56862207,
        "last_stamp_ns": 1706671529600216790,
        "unique_scan_capture_complete": True,
        "bias_ready_scan_extra_unrecorded_undeskewed_duplicate_in_online_author_map": True,
        "pre_bias_scans_excluded_due_no_valid_pose": True,
        "test_scans_or_GT_used_for_map": False,
        "note": "Capture records the normal deskewed mapping update for every unique accepted scan. The bias-ready scan is also integrated once directly before the normal pipeline path; this same-scan duplicate is not included as an independent support record.",
    },
    "frozen_map": {
        "15cm_centroid_path": "/home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd",
        "sha256": "ccf6f12178a6ae0aaa5ea88b5c726c2e86d490bfcca7c02797d2fb62fd1a2022",
        "points": 601555,
        "ndt_leaf_count": 11078,
        "below_native_minimum_or_bad_leaf_count": 1544,
        "planar_qualified_leaf_count": 9447,
        "max_recomputed_leaf_mean_delta_m": 0.0,
        "bievr_map_voxels": 48277,
        "bievr_observed_voxels": 42778,
        "max_size_configured": 1500000,
        "lru_eviction_triggered": False,
        "same_2400_scan_source_for_both_maps": True,
        "map_changed_this_task": False,
    },
    "thresholds": {
        "raw_near_m": 0.30,
        "raw_near_sensitivity_m": 0.10,
        "cell_centroid_radius_bound_m": 0.259807621,
        "coarse_leaf_physical_footprint_m": 0.30,
        "minimum_c_only_points": 250,
        "minimum_c_only_fraction_of_fine": 0.20,
        "frames_required": 2,
    },
    "focus_frame_summary": frames,
    "focus_neither_attribution": loss_rows,
    "focus_totals": {
        "neither_source_points": 12347,
        "neither_with_raw_near_030m": 216,
        "fraction_raw_near_030m": 216 / 12347,
        "neither_with_two_distinct_scan_ids_030m": 207,
        "fraction_two_scan_support": 207 / 12347,
        "raw_near_010m": 41,
        "no_direct7_leaf": 11738,
        "no_direct7_leaf_with_raw_near_030m": 0,
        "normal_distance_fail": 297,
        "finite_footprint_fail": 312,
        "no_qualifying_plane": 0,
        "raw_near_but_nearest_15cm_rep_over_030m": 32,
        "raw_near_and_nearest_rep_within_030m": 184,
        "old_c_only": [63, 20, 34],
        "old_fine_effective": [2101, 723, 708],
        "old_c_only_ratios": [63 / 2101, 20 / 723, 34 / 708],
        "frames_passing_original_c_only_threshold": 0,
        "frames_required": 2,
    },
    "orientation_proxy_qualification": {
        "two_scan_support_is_only_neighbor_scan_proxy": True,
        "two_scan_view_angle_median_deg_by_focus_frame": [0.920687615, 0.32362495, 1.137509375],
        "two_scan_origin_baseline_median_by_focus_frame": [0.0720381899, 0.00438379394, 0.047804421],
        "independent_survey_or_measurement_claim": False,
    },
    "reference_position_counterfactual": reference.to_dict(orient="records"),
    "limitations": [
        "Raw-near distance is measured at the causal F-ID predicted pose and is a geometric proximity statistic, not a surface correspondence or independent physical-visibility truth.",
        "Reference counterfactual is position-only, strict <=60ms, keeps causal attitude, and is offline only; it cannot identify orientation error.",
        "A/B/C/D physical root cause cannot be uniquely separated without independent return attitude/visibility ground truth.",
        "No map rebuild, U optimization, continuous U trajectory, or ROS replay was run because the preregistered U eligibility failed.",
    ],
    "cross_dataset_eligibility": {
        "Boreas": "PRIORITY_CONDITIONAL_FULL_ROUTE_MULTISCALE_NDT; independent winter map and spring query; full 8866 history, two severe events; reference shares Applanix IMU hardware.",
        "FusionPortable_Corridor": "CONDITIONAL_FULL_ROUTE_NDT_MULTISCALE; frozen TLS map and 5726 history; 4404 strict map-related reference pairs; no BIEVR raw echo claims.",
        "IILABS": "NORMAL_REGRESSION_ONLY; independent DIFF map, OMNI/OptiTrack; previously exposed 677/910 scan runs.",
        "Newer_College_Short": "CONDITIONAL_SUPPLEMENT; full 15301 historical NDT run, map-derived reference and conditional Base/CSV orientation semantics; not 10Hz.",
    },
    "github": "PENDING",
}

def json_default(value):
    if hasattr(value, "item"):
        return value.item()
    raise TypeError(type(value).__name__)

(doc / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False, default=json_default) + "\n")
print(f"Wrote {doc / 'results.json'}")
