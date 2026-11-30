"""Offline pose assessment after the candidate and ranking outputs are sealed."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from assets import HERE, HOME, Q8, Q10, Q10B, R1, matrix, public_cases, read_pcd, rows, vector, write
from core import chart
from run import digest


def reference(cfg):
    sys.path.insert(0, str(HOME/"p64_r3_q9_ws/docs/p64_r2_q1_candidate_search"))
    from prepare_inputs import read_omni_reference, interpolate as omni
    stamps = {key: int(rows(Q8/"native"/key/"trajectory.csv")[35]["stamp_ns"]) for key in ("W1", "W2", "W3")}
    ts, trajectory = read_omni_reference(max(stamps.values()))
    refs = dict(Control_detail=np.eye(4), Control_flat=np.eye(4))
    for case in public_cases(cfg):
        if case.name.startswith("W"):
            refs[case.name] = omni(ts, trajectory, stamps[case.name.split("_")[0]], True)
        else:
            entry = next(r for r in rows(Q10B/"FIRST_FAILURE_DATA_FLOW.csv") if int(r["frame"]) == cfg["hilti_frame"])
            refs[case.name] = matrix(entry["t_reference"])
    return refs


def metrics(pose, ref, weak, t0, cfg):
    distance = pose[:3, 3] - ref[:3, 3]
    translation = np.linalg.norm(distance)
    rot = Rotation.from_matrix(ref[:3, :3].T @ pose[:3, :3]).magnitude() * 180 / np.pi
    scale = cfg["geometry_scale_m_per_rad"]
    twist = chart(t0, pose, scale) - chart(t0, ref, scale)
    weak_err = twist @ weak
    world_ax = t0[:3, :3] @ weak[:3]
    physical_trans = np.linalg.norm(world_ax)
    physical_rot = np.linalg.norm(weak[3:])
    weak_trans = distance @ (world_ax / physical_trans) if physical_trans > .98 else ""
    strong_trans = np.sqrt(max(0., translation**2-weak_trans**2)) if weak_trans != "" else ""
    return dict(translation_m=translation, rotation_deg=rot, weak_scaled_m=weak_err,
                strong_scaled_m=np.linalg.norm(twist-weak_err*weak), reference_weak_slot=chart(t0, ref, scale)@weak,
                weak_translation_m=weak_trans, strong_translation_m=strong_trans,
                weak_rotation_deg=weak_err/scale*180/np.pi if physical_rot > .98 else "",
                correct=bool(translation<=cfg["correct_translation_m"] and rot<=cfg["correct_rotation_deg"]))


def main(run, out):
    out.mkdir(exist_ok=True, parents=True)
    seal = json.loads((run/"seal.json").read_text())
    assert seal["protocol"] == digest(HERE/"protocol.json")
    for p, h in seal["tables"].items():
        assert digest(run/p) == h, p
    cfg = json.loads((HERE/"protocol.json").read_text())
    cases = {c.name: c for c in public_cases(cfg)}
    synthetic = np.eye(4)
    synthetic[:3, 3] = [.30, .04, -.03]
    refs = reference(cfg)
    manifest = {r["case"]: r for r in rows(run/"DEGENERACY_EVENT_MANIFEST.csv")}
    names = ["WEAK_SUBSPACE_HYPOTHESIS_GENERATION", "CANDIDATE_RANKING_COMPARISON",
             "MODULE_ABLATION_RESULTS", "MODE_PRESERVING_REFINEMENT"]
    for name in names:
        rec = rows(run/f"{name}.csv")
        for r in rec:
            case = r["case"]
            t0 = cases[case].origin if case in cases else synthetic
            weak = np.fromstring(manifest[case]["axis_scaled"], sep=";")
            if r.get("pose") and refs[case] is not None:
                r.update(metrics(matrix(r["pose"]), refs[case], weak, t0, cfg))
        write(out/f"{name}.csv", rec)

    recall = []
    generation = rows(out/"WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv")
    for key in manifest:
        for arm in ("FULL_MULTI_START", "H0", "H1"):
            group = [r for r in generation if r["case"] == key and r["arm"] == arm]
            good = [r for r in group if r["qualified"] == "True"]
            correct = [r for r in group if r["correct"] == "True"]
            eligible = [r for r in good if r["correct"] == "True"]
            goal = float(group[0]["reference_weak_slot"])
            bin_width = cfg["weak_offsets_m_equivalent"][1] - cfg["weak_offsets_m_equivalent"][0]
            slots = [float(r["u"]) for r in group]
            number = np.array([float(r["weak_scaled_m"])+goal for r in good])
            recall.append(dict(case=key, category=manifest[key]["category"], arm=arm, slots=len(group),
                               qualified=len(good), reference_weak_slot=goal,
                               weak_slot_in_grid=min(slots)<=goal<=max(slots),
                               approximate_weak_modes=len(set(np.round(number/bin_width))),
                               correct_generated=len(correct), correct_retained=len(eligible),
                               correct_lost=len(correct)-len(eligible),
                               fixed_eval=sum(int(r["evaluations"]) for r in group),
                               ndt_full_fit=sum(int(r["ndt_fits"]) for r in group),
                               ndt_iterations=sum(int(r["ndt_iterations"]) for r in group),
                               pose_generation_wall_s=sum(float(r["elapsed_s"]) for r in group),
                               nearest_weak_m=min(abs(float(r["weak_scaled_m"])) for r in group)))
    write(out/"CANDIDATE_RECALL_RESULTS.csv", recall)
    rankings = rows(out/"CANDIDATE_RANKING_COMPARISON.csv")
    detail = []
    for case in manifest:
        for arm in ("B0","B1","B2","B3","FULL_PLANE","B4","B5","B6"):
            family = [r for r in rankings if r["case"] == case and r["arm"] == arm and r["rank"]]
            if not family:
                detail.append(dict(case=case, arm=arm, status="NO_SHARED_SUPPORT"))
                continue
            ranks = [int(r["rank"]) for r in family if r["correct"] == "True"]
            best = family[0]
            detail.append(dict(case=case, arm=arm, status="EVALUATED", top_1_correct=best["correct"],
                best_correct_rank=min(ranks) if ranks else "", top_3=bool(ranks and min(ranks)<=3),
                weak_scaled_m=best["weak_scaled_m"], weak_translation_m=best["weak_translation_m"],
                strong_scaled_m=best["strong_scaled_m"], translation_m=best["translation_m"], rotation_deg=best["rotation_deg"]))
    write(out/"REDUNDANCY_SUPPRESSION_RESULTS.csv", detail)
    p = rows(out/"MODULE_ABLATION_RESULTS.csv")
    summary = []
    for label in sorted({(r["arm"],r["category"]) for r in p}):
        g = [r for r in p if (r["arm"],r["category"]) == label]
        summary.append(dict(arm=label[0], category=label[1], n=len(g),
                            translation_rmse_m=np.sqrt(np.mean([float(r["translation_m"])**2 for r in g])),
                            rotation_rmse_deg=np.sqrt(np.mean([float(r["rotation_deg"])**2 for r in g])),
                            strong_scaled_rmse_m=np.sqrt(np.mean([float(r["strong_scaled_m"])**2 for r in g])),
                            weak_scaled_rmse_m=np.sqrt(np.mean([float(r["weak_scaled_m"])**2 for r in g])),
                            correct=sum(r["correct"] == "True" for r in g)))
    write(out/"AB_SUMMARY.csv", summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("sealed", type=Path)
    parser.add_argument("output", type=Path)
    a = parser.parse_args()
    main(a.sealed, a.output)
