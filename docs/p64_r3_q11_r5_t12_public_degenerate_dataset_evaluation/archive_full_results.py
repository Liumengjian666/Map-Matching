#!/usr/bin/env python3
"""Archive whole-stream engineering baselines and the fixed recovery diagnostic prefix."""
import argparse
import csv
import gzip
import json
from pathlib import Path
import re

import numpy as np

from evaluate_enwide import compare, matched, summarize


def read(path):
    with path.open() as source:
        return list(csv.DictReader(source))


def write(path, records):
    with path.open("w", newline="") as target:
        out = csv.DictWriter(target, list(records[0]), lineterminator="\n")
        out.writeheader()
        out.writerows(records)


def metadata(run, method):
    filename = run.parent / (method + ".time.txt")
    profile = filename.read_text()
    peak = int(re.search(r"Maximum resident set size \(kbytes\): (\d+)", profile)[1])
    assert re.search(r"Exit status: 0\s*$", profile)
    rows = read(run / "trajectory.csv")
    return peak, rows


def archive(run, out):
    survey_fit = json.loads((run / "enwide_contract/survey_fit.json").read_text())
    r = np.array(survey_fit["r_Gs_M"])
    offset = np.array(survey_fit["t_Gs_M_m"])
    axis = np.array(survey_fit["axis_Gs"])
    lever = np.array([-.006253, .011775, .10825])
    reference = np.loadtxt(run / "assets/gt-tunnel_d.csv")
    protocol = json.loads(Path(__file__).with_name("full_protocol.json").read_text())
    result, runtime, scores, event_records, coverage = [], [], [], [], []
    groups = (("raw", "enwide_continuous"), ("survey_aided", "enwide_survey_continuous"),
              ("recovery_prefix", "enwide_recovery_diag"))
    for kind, folder in groups:
        arms = ("D0", "E0", "T10") if kind == "recovery_prefix" else protocol["methods"]
        for arm in arms:
            path = run / folder / arm
            peak, traj = metadata(path, arm)
            metric, series = compare(path, reference, r, offset, axis, lever, protocol)
            expected = 329 if kind == "recovery_prefix" else 1189
            assert len(traj) == expected
            assert max(int(v["updates"]) for v in traj) <= 1
            assert min(int(v["updates"]) for v in traj) >= 0
            scores.extend({"scope": kind, **sample} for sample in series)
            runtime_ms = metric["core_ms"]
            elapsed_s = sum(float(x["total_s"]) for x in traj)
            runtime.append(dict(scope=kind, method=arm, frames=len(traj),
                                median_core_ms=runtime_ms["median"], p95_core_ms=runtime_ms["p95"],
                                max_core_ms=runtime_ms["max"], peak_rss_kib=peak,
                                aggregate_core_fps=len(traj) / elapsed_s,
                                max_map_updates=max(int(x["updates"]) for x in traj)))
            positional = metric["position_m_conditional"]
            row = dict(scope=kind, method=arm, status="CONDITIONAL_MAP_REFERENCE",
                       frames_out=len(traj), expected_frames=expected, reference_pairs=metric["position_reference_pairs"],
                       ape_rmse_m=positional["rmse"], ape_median_m=positional["median"],
                       ape_p95_m=positional["p95"], max_pos_m=positional["max"],
                       rpe_1s_m=metric["rpe_1s_m"]["rmse"],
                       longitudinal_rmse_m=metric["axis_error_m_conditional"]["rmse"],
                       transverse_rmse_m=metric["transverse_error_m_conditional"]["rmse"],
                       valid_native_axis_frames=metric["axis_angle_valid_frames"],
                       potential_events=len(metric["potential_events_conditional"]),
                       qualified_events="", note="No independently certified common station frame")
            result.append(row)
            if kind != "recovery_prefix":
                continue
            events = read(path / "t5_events.csv")
            risk = read(path / "t11_policy.csv")
            banks = read(path / "t5_bank.csv")
            count = lambda key: sum(int(x[key]) for x in events)
            attempts = [x for x in events if int(x["trigger"])]
            # Actual per-frame stage sum, not entire core time.
            stages = ("det_s", "coarse_s", "bank_s", "geom_s", "fine_s", "guard_s")
            full = [x for x in events if float(x["fine_s"]) > 0]
            stage = summarize([sum(float(x[k]) for k in stages) * 1000 for x in full])
            switches = [x for x in events if int(x["submitted_switch"])]
            stamps = np.array([int(x["stamp_ns"]) for x in traj]) / 1e9
            matched_reference, oracle = matched(stamps, reference, protocol["reference_max_interpolation_bracket_s"])
            best_distance = {}
            for entry in banks:
                fr = int(entry["frame"])
                if not matched_reference[fr]:
                    continue
                pose = np.fromstring(entry["pose"], sep=";").reshape(4, 4)
                prism = (pose[:3, :3] @ lever + pose[:3, 3]) @ r.T + offset
                distance = np.linalg.norm(prism - oracle[fr])
                best_distance[fr] = min(best_distance.get(fr, np.inf), distance)
            for k, sample in enumerate(series):
                coverage.append(dict(method=arm, frame=k, time_s=sample["time_s"],
                                     trigger=events[k]["trigger"], admitted=events[k]["accepted"],
                                     submitted_switch=events[k]["submitted_switch"],
                                     candidate_min_prism_error_m_conditional=best_distance.get(k, ""),
                                     final_prism_error_m_conditional=sample["position_error_m"],
                                     status=events[k]["status"], guard=events[k]["final_check"]))
            event_records.append(dict(method=arm, frames=len(events), triggers=len(attempts),
                                      candidate_bank_rows=len(banks), admitted=count("accepted"),
                                      candidate_switch_proposed=count("switched"),
                                      candidate_switch_submitted=len(switches),
                                      first_search_frame=attempts[0]["frame"] if attempts else "",
                                      first_submitted_switch_frame=switches[0]["frame"] if switches else "",
                                      full_fine_calls=len(full),
                                      full_stage_median_ms=stage.get("median", ""),
                                      risk_S2=sum(str(x["risk_state"]) == "2" for x in risk),
                                      terminal_longitudinal_error_m=next(x["longitudinal_error_m"] for x in reversed(series)
                                                                        if x["reference_bracket_valid"]),
                                      position_rmse_m_conditional=positional["rmse"], certified_recovery_rate=""))
            write(out / f"{arm}_PREFIX_RISK_AND_SEARCH.csv", risk)
    write(out / "BASELINE_FAILURE_RESULTS.csv", [r for r in result if r["scope"] != "recovery_prefix"])
    write(out / "T10_COMPARISON_RESULTS.csv", event_records)
    write(out / "CANDIDATE_FAILURE_ANALYSIS.csv", coverage)
    write(out / "RUNTIME_RESULTS.csv", runtime)
    with gzip.open(out / "FULL_TRAJECTORIES_AND_SUPPORT.csv.gz", "wt", newline="") as target:
        out_csv = csv.DictWriter(target, list(scores[0]), lineterminator="\n")
        out_csv.writeheader()
        out_csv.writerows(scores)
    for label in ("enwide_contract", "enwide_survey_contract"):
        assert (run / label / "conditional_series.csv").is_file()
    data = json.loads((out / "results.json").read_text())
    data.update(scope="two full independent-map baseline matrices plus conditional recovery prefix",
                baseline_runs=8, conditional_replay_runs=3, formal_localization_runs=0,
                baseline_results=result, recovery_prefix=event_records)
    (out / "results.json").write_text(json.dumps(data, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    archive(args.run, args.out)


if __name__ == "__main__":
    main()
