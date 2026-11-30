"""Run blinded constrained NDT, candidate selection and refinement experiments."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import resource
from time import perf_counter

import numpy as np

from assets import HERE, matrix, pcd, public_cases, read_pcd, synthetic, vector, write
from core import (Native, blocks, bounded_search, chart, delta, protected, quota_random,
                  rows_at_source, stratified, sweep6, transform, voxel)
from geometry import Geometry, icp, variants


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for data in iter(lambda: f.read(2**20), b""):
            h.update(data)
    return h.hexdigest()


def record_pose(table, case, arm, pose, elapsed, **fields):
    table.append(dict(case=case.name, arm=arm, category=case.category,
                      pose=vector(pose), elapsed_s=elapsed, **fields))


def geometry_pairs(source, geometry, pose, radius):
    d, ids = geometry.tree.query(transform(source, pose))
    unique, labels = np.unique(ids, return_inverse=True)
    desc = geometry.describe(unique)
    valid = (d <= radius) & desc["valid"][labels]
    return desc["normal"][labels], valid


def axes(rows, case, scale):
    h = rows.T @ rows
    eig = np.linalg.eigvalsh(h)
    if case.axis_world is None:
        U = np.linalg.eigh(h)[1]
        w = U[:, 0]
    else:
        w = np.r_[case.origin[:3, :3].T @ case.axis_world, np.zeros(3)]
    w /= np.linalg.norm(w)
    if w[np.argmax(abs(w))] < 0:
        w *= -1
    # Keep the weak axis exactly and diagonalize the restricted strong block.
    Q = np.linalg.qr(w.reshape(-1, 1), mode="complete")[0][:, 1:]
    S = Q @ np.linalg.eigh(Q.T @ h @ Q)[1]
    return eig, S, w


def points_audit(table, case, selections, J, S, w, labels):
    H = J.T @ J
    base = S.T @ H @ S
    eigen, W = np.linalg.eigh(base)
    inverse_root = (W / np.sqrt(np.maximum(eigen, 1e-12))) @ W.T
    for name, ids in selections.items():
        hs = J[ids].T @ J[ids]
        k = S.T @ hs @ S
        table.append(dict(case=case.name, arm=name, count=len(ids), blocks=len(np.unique(labels[ids])),
                          weak_abs=float(w @ hs @ w), weak_ratio=float((w @ hs @ w) / max(w @ H @ w, 1e-12)),
                          strong_trace_ratio=float(np.trace(k) / np.trace(base)),
                          strong_axes_retained=vector(k.diagonal()/base.diagonal()),
                          strong_min_generalized_ratio=float(np.linalg.eigvalsh(inverse_root @ k @ inverse_root)[0]),
                          strong_spectrum=vector(np.linalg.eigvalsh(k)),
                          coupling_norm=float(np.linalg.norm(S.T @ hs @ w)),
                          schur_weak=float(w @ hs @ w - (w @ hs @ S) @ np.linalg.pinv(k, hermitian=True) @ (S.T @ hs @ w))))


def structure_inventory(map_geom, source_desc, bundle, cube, case, table):
    rows = cube.shape[0]
    desc = bundle["desc"]
    for domain, x in (("SCAN", source_desc), ("MAP_ACROSS_CANDIDATES", desc)):
        fine = x["fine"]
        table.append(dict(case=case.name, domain=domain, points=len(fine), enough_12cm=int((x["small_count"] >= 6).sum()),
                          enough_30cm=int((x["big_count"] >= 12).sum()), stable=int(x["valid"].sum()),
                          offsets_25_180_mm=int(((x["offset"] >= .025) & (x["offset"] <= .18) & fine).sum()),
                          bends=int(((x["bend"] < .94) & fine).sum()), structures=int(fine.sum()),
                          saturated_12cm=int((x["small_count"] > 128).sum()), saturated_30cm=int((x["big_count"] > 128).sum()),
                          support_state="PCA_PROPOSAL"))


def run_case(case, cfg, library, out, tables):
    start = perf_counter()
    scale = cfg["geometry_scale_m_per_rad"]
    radius, clip = cfg["geometry_correspondence_m"], cfg["geometry_clip_m"]
    source = read_pcd(case.scan)
    if not np.all(np.isfinite(source)):
        raise ValueError(f"nonfinite scan {case.name}")
    t0 = case.origin
    cloud = read_pcd(case.fine_map)
    center = transform(source, t0)
    margin = 1.6 + np.linalg.norm(source, axis=1).max() * .12
    lo, hi = center.min(0)-margin, center.max(0)+margin
    keep = ((cloud >= lo) & (cloud <= hi)).all(1)
    geom = Geometry(cloud[keep])
    del cloud
    labels = blocks(source, cfg["spatial_block_m"])
    rng = np.random.default_rng(cfg["random_seed"])
    timer = perf_counter()
    normals, valid = geometry_pairs(source, geom, t0, radius)
    J = rows_at_source(source, normals, t0, scale) * valid[:, None]
    eig, S, weak = axes(J[valid], case, scale)
    tables["DEGENERACY_EVENT_MANIFEST"].append(dict(case=case.name, category=case.category, original_offset_m=case.offset,
        spectrum=vector(eig), translation_spectrum=vector(np.linalg.eigvalsh(J[:, :3].T @ J[:, :3])),
        rotation_spectrum=vector(np.linalg.eigvalsh(J[:, 3:].T @ J[:, 3:])),
        basis_s=vector(S), axis_scaled=vector(weak), rotation_fraction=float(weak[3:] @ weak[3:]),
        n_pointplane=int(valid.sum()), min_over_trace=eig[0]/sum(eig),
        detector_s=perf_counter()-timer, trigger="FIXED_DIAGNOSTIC_ONLY"))
    all_ids = np.arange(len(source))
    budget = len(source)//2
    wsel = np.sort(np.argsort(-(J @ weak)**2, kind="stable")[:budget])
    subsets = dict(FULL=all_ids, VOXEL=voxel(source, budget),
                   SPATIALLY_MATCHED_RANDOM=quota_random(labels, wsel, rng),
                   WEAK=wsel, EAMC_TYPE=stratified(labels*3+np.argmax(abs(normals), axis=1),
                                                 np.sum(J**2, axis=1), budget),
                   GELFAND_TYPE=sweep6(J, np.column_stack([weak, S]), budget),
                   PROTECTED=protected(J, S, labels, budget))
    points_audit(tables["STRONG_DIRECTION_POINT_PRESERVATION"], case, subsets, J, S, weak, labels)
    native = Native(library, case.target, case.scan)
    native.select(all_ids)
    tick = perf_counter()
    t_a, nit, ok = native.fit(t0)
    record_pose(tables["MODULE_ABLATION_RESULTS"], case, "A0", t_a, perf_counter()-tick, iterations=nit, converged=ok)
    for arm, mask in (("A1", "FULL"), ("A2", "VOXEL"), ("A3", "EAMC_TYPE")):
        native.select(subsets[mask])
        tick = perf_counter()
        pose, nit, ok = native.fit(t_a)
        record_pose(tables["MODULE_ABLATION_RESULTS"], case, arm, pose, perf_counter()-tick, iterations=nit, converged=ok)
    for arm, basis in (("A4_XICP_TYPE", S), ("A5_POINT_PLANE", np.eye(6))):
        tick = perf_counter()
        pose, support, used = icp(source, geom, t0, scale, basis, clip, radius)
        record_pose(tables["MODULE_ABLATION_RESULTS"], case, arm, pose, perf_counter()-tick, support=support, evaluations=used)
    native.select(subsets["PROTECTED"])
    bound = cfg["strong_bound_m_equivalent_per_coordinate"]
    box = (-np.full(5, bound), np.full(5, bound))
    steps = cfg["strong_steps_m_equivalent"]
    weak_slots = np.array(cfg["weak_offsets_m_equivalent"])

    def pose_at(u, v):
        return t0 @ delta(weak*u + S@v, scale)

    t_phase = perf_counter()
    sc, nn, tries = bounded_search(lambda v: -native.score(pose_at(0, v))[0], np.zeros(5), box, steps)
    ts = pose_at(0, sc)
    assert abs(chart(t0, ts, scale) @ weak) < 1e-8
    t_solver = perf_counter() - t_phase
    native.select(all_ids)
    normal_poses = []
    for idx, u in enumerate(weak_slots):
        tick = perf_counter()
        # Equal seed-slot comparison. Actual 6DoF iteration and elapsed budget are logged.
        opt, nit, ok = native.fit(pose_at(u, np.zeros(5)))
        native_score, associated = native.score(opt)
        normal_poses.append(opt)
        record_pose(tables["WEAK_SUBSPACE_HYPOTHESIS_GENERATION"], case, "FULL_MULTI_START", opt,
                    perf_counter()-tick, index=idx, u=u, evaluations=1, ndt_iterations=nit,
                    ndt_fits=1, native_reward=native_score, associated=associated, converged=ok,
                    qualified=bool(ok and associated > 0), strong_delta=vector(S.T @ chart(t0, opt, scale)))
    hp = {}
    for family in ("H0", "H1"):
        native.select(subsets["PROTECTED"])
        t_phase = perf_counter()
        family_poses = []
        ph = []
        for idx, u in enumerate(weak_slots):
            tick = perf_counter()
            vc, cost, count = sc, -native.score(pose_at(u, sc))[0], 1
            if family == "H1":
                vc, cost, count = bounded_search(lambda v: -native.score(pose_at(u, v))[0], sc, box, [.02])
                count += 1
            pose = pose_at(u, vc)
            axis_error = abs(chart(t0, pose, scale) @ weak-u)
            assert axis_error < 1e-8
            _, associated = native.score(pose)
            family_poses.append(pose)
            ph.append(associated >= max(12, int(.20 * len(subsets["PROTECTED"]))))
            record_pose(tables["WEAK_SUBSPACE_HYPOTHESIS_GENERATION"], case, family, pose, perf_counter()-tick,
                        index=idx, u=u, weak_chart_residual=axis_error, strong_delta=vector(vc),
                        evaluations=count+1, ndt_fits=0, ndt_iterations=0, native_reward=-cost, associated=associated,
                        qualified=ph[-1], strong_objective_points=len(subsets["PROTECTED"]))
        hp[family] = (np.stack(family_poses), np.array(ph))
        tables["runtime_breakdown"].append(dict(case=case.name, stage=family, elapsed_s=perf_counter()-t_phase))
    tables["runtime_breakdown"].append(dict(case=case.name, stage="STRONG_SOLVE", elapsed_s=t_solver,
                                          score_evaluations=tries, weak_locked_residual=abs(chart(t0, ts, scale) @ weak)))
    poses, eligible = hp["H1"]
    tick = perf_counter()
    source_desc = Geometry(source).describe(all_ids)
    bundle = variants(source, source_desc, geom, poses, t0, radius)
    structure_inventory(geom, source_desc, bundle, poses, case, tables["FINE_STRUCTURE_EXTRACTION_ANALYSIS"])
    tables["runtime_breakdown"].append(dict(case=case.name, stage="INDEPENDENT_PCA_AND_ASSOCIATION", elapsed_s=perf_counter()-tick))
    candidates = np.flatnonzero(eligible)
    scores = {}
    for arm, field in (("B0", "FULL"), ("B1", "VOXEL"), ("B2", "SPATIALLY_MATCHED_RANDOM"), ("B3", "WEAK")):
        native.select(subsets[field])
        scores[arm] = {i: -native.score(poses[i])[0] / len(subsets[field]) for i in candidates}
    selected_fine = {}
    costs = np.minimum(bundle["residual"]**2, clip**2)
    for variant, masks in bundle["masks"].items():
        shared = np.flatnonzero(np.all(masks[candidates], axis=0)) if len(candidates) else np.array([], dtype=int)
        good = len(shared) >= cfg["geometry_min_shared"] and len(np.unique(labels[shared])) >= cfg["geometry_min_blocks"]
        for i in range(len(poses)):
            idxs = np.flatnonzero(masks[i])
            tables["INDEPENDENT_STRUCTURE_MATCHING"].append(dict(case=case.name, variant=variant, index=i,
                own_support=len(idxs), shared_support=len(shared), shared_blocks=len(np.unique(labels[shared])),
                shared_mean_loss_m2=float(costs[i, shared].mean()) if len(shared) else "",
                average_nn_m=float(bundle["distance"][i, idxs].mean()) if len(idxs) else "",
                status="COMPARABLE_SHARED_IDS" if good and eligible[i] else "UNQUALIFIED_COMPARISON"))
        if variant == "FULL" and good:
            scores["FULL_PLANE"] = {i: float(costs[i, shared].mean()) for i in candidates}
        if variant == "F2" and good:
            for method, sample in (("B4", shared), ("B5", np.intersect1d(shared, subsets["VOXEL"])),
                                   ("B6", np.intersect1d(shared, wsel))):
                if method != "B4":
                    # Point-count-match B5/B6 using the same available minimum.
                    budget_fine = min(len(np.intersect1d(shared, subsets["VOXEL"])), len(np.intersect1d(shared, wsel)))
                    sample = sample[:budget_fine]
                if len(sample) >= cfg["geometry_min_shared"] and len(np.unique(labels[sample])) >= cfg["geometry_min_blocks"]:
                    selected_fine[method] = sample
                    scores[method] = {i: float(costs[i, sample].mean()) for i in candidates}
    shared_geo = bundle["masks"]["FULL"][candidates].all(axis=0) if len(candidates) else np.zeros(len(source), bool)
    if len(candidates) > 1:
        a, b = candidates[0], candidates[-1]
        dist = np.linalg.norm(bundle["q"][a] - bundle["q"][b], axis=1)
        tables["CANDIDATE_GEOMETRIC_DIFFERENCE"].append(dict(case=case.name, candidate_low=a, candidate_high=b,
            shared_geometric_ids=int(shared_geo.sum()), common_normal_cosine_median=np.median(abs(
                np.einsum("ij,ij->i", bundle["normal"][a,shared_geo], bundle["normal"][b,shared_geo]))) if shared_geo.any() else "",
            shared_pointplane_residual_difference_rms_m=np.sqrt(np.mean(
                (bundle["residual"][a,shared_geo]-bundle["residual"][b,shared_geo])**2)) if shared_geo.any() else "",
            map_endpoint_movement_m=np.median(dist[shared_geo]) if shared_geo.any() else "",
            physical_labels="UNVERIFIED_PCA_PROPOSALS" if "Control" not in case.name else "KNOWN_SYNTHETIC"))
    for arm in ("B0", "B1", "B2", "B3", "FULL_PLANE", "B4", "B5", "B6"):
        if not scores.get(arm):
            tables["CANDIDATE_RANKING_COMPARISON"].append(dict(case=case.name, arm=arm, status="NO_SHARED_SUPPORT", index="", rank=""))
            continue
        order = sorted(scores[arm], key=scores[arm].get)
        for rank, i in enumerate(order, 1):
            tables["CANDIDATE_RANKING_COMPARISON"].append(dict(case=case.name, arm=arm, status="RANKED", index=i,
                rank=rank, cost=scores[arm][i], pose=vector(poses[i]), u=weak_slots[i]))
        record_pose(tables["MODULE_ABLATION_RESULTS"], case, arm, poses[order[0]], 0., timing="see candidate and stage timers")
    if scores.get("B4") or scores.get("FULL_PLANE"):
        choice = "B6" if scores.get("B6") else ("B4" if scores.get("B4") else "FULL_PLANE")
        win = min(scores[choice], key=scores[choice].get)
        initial = poses[win]
        v = S.T @ chart(t0, initial, scale)
        u = weak_slots[win]
        native.select(all_ids)
        timer = perf_counter()
        fit, iterations, ok = native.fit(initial)
        reftime = perf_counter()-timer
        sample = selected_fine.get(choice, np.flatnonzero(shared_geo))
        q = bundle["q"][win, sample]
        n = bundle["normal"][win, sample]

        def objective(uk, vk):
            residual = np.einsum("ij,ij->i", transform(source[sample], pose_at(uk, vk))-q, n)
            return np.minimum(residual**2, clip**2).mean()

        timer = perf_counter()
        u_lo, u_hi = max(weak_slots[0], u-.024), min(weak_slots[-1], u+.024)
        step_u, _, wu_count = bounded_search(lambda u_: objective(u_[0], v), [u], ([u_lo], [u_hi]), [.012, .006, .003])
        weak_time = perf_counter()-timer
        timer = perf_counter()
        # Alternating bounded strong NDT and weak point-plane steps in the same chart.
        native.select(subsets["PROTECTED"])
        profile, _, st_count = bounded_search(lambda z: -native.score(pose_at(step_u[0], z))[0],
                                               v, (np.maximum(box[0], v-.02), np.minimum(box[1], v+.02)), [.01])
        final_u, _, joint_count = bounded_search(lambda z: objective(z[0], profile), step_u,
                                                ([u_lo], [u_hi]), [.006, .003])
        joint_time = perf_counter()-timer
        for name, p, count, elapsed in (("O0", initial, 0, 0), ("O1", fit, iterations, reftime),
            ("O2", pose_at(step_u[0], v), wu_count, weak_time),
            ("O3", pose_at(final_u[0], profile), st_count+joint_count, joint_time)):
            uw = float(chart(t0, p, scale) @ weak)
            record_pose(tables["MODE_PRESERVING_REFINEMENT"], case, name, p, elapsed, starting_arm=choice,
                        fixed_support=len(sample), objective_or_iterations=count, native_converged=ok if name=="O1" else "",
                        winner_u=u, output_u=uw, mode_bin_preserved=bool(abs(uw-u)<.025))
            if name == "O3" and choice == "B6":
                record_pose(tables["MODULE_ABLATION_RESULTS"], case, "B7", p, elapsed, comparison="FIXED_TRIAL_ONLY")
    if case.offset < 0 or not case.name.startswith("W"):
        viz = out/"visuals"
        viz.mkdir(exist_ok=True)
        # Real coordinates on disk, with deterministic visual-only decimation of large overlays.
        pcd(viz/f"{case.name}_scan.pcd", transform(source, t0))
        pcd(viz/f"{case.name}_map.pcd", geom.xyz[::max(1, len(geom.xyz)//10000)])
        pcd(viz/f"{case.name}_strong.pcd", transform(source[subsets["PROTECTED"]], t0))
        pcd(viz/f"{case.name}_weak.pcd", transform(source[wsel], t0))
        pcd(viz/f"{case.name}_removed.pcd", transform(source[np.setdiff1d(all_ids, wsel)], t0))
        pcd(viz/f"{case.name}_hypotheses.pcd", poses[:, :3, 3])
        proposed = np.flatnonzero(source_desc["fine"])
        if len(proposed):
            pcd(viz/f"{case.name}_structures.pcd", transform(source[proposed], t0))
        if len(candidates):
            choice = min(scores.get("B4") or scores["B0"], key=(scores.get("B4") or scores["B0"]).get)
            spec = np.flatnonzero(bundle["masks"]["F2"][choice])
            if len(spec):
                pcd(viz/f"{case.name}_correspondence_source.pcd", transform(source[spec], poses[choice]))
                pcd(viz/f"{case.name}_correspondence_target.pcd", bundle["q"][choice, spec])
                np.savetxt(viz/f"{case.name}_correspondence_lines.csv",
                           np.c_[transform(source[spec], poses[choice]), bundle["q"][choice,spec]],
                           delimiter=",", fmt="%.7f", header="sx,sy,sz,tx,ty,tz", comments="")
    native.close()
    tables["runtime_breakdown"].append(dict(case=case.name, stage="ALL", elapsed_s=perf_counter()-start,
                                          score_evaluations=native.evaluations, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("library", type=lambda v: Path(v).resolve())
    parser.add_argument("output", type=lambda v: Path(v).resolve())
    parser.add_argument("--case", action="append", default=[])
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((HERE/"protocol.json").read_text())
    synth_dir = out/"synthetic_inputs"
    synth_dir.mkdir(exist_ok=True)
    cases = list(public_cases(cfg)) + [synthetic(synth_dir, x, cfg["random_seed"]) for x in (True, False)]
    tables = defaultdict(list)
    inventory = {}
    for case in cases:
        if args.case and case.name not in args.case:
            continue
        print(case.name, flush=True)
        for p in (case.scan, case.target, case.fine_map):
            if str(p) not in inventory:
                inventory[str(p)] = digest(p)
        run_case(case, cfg, args.library, out, tables)
        for name, data in tables.items():
            write(out/f"{name}.csv", data)
    seal = {p.name: digest(p) for p in sorted(out.glob("*.csv"))}
    (out/"seal.json").write_text(json.dumps(dict(inputs=inventory, protocol=digest(HERE/"protocol.json"), tables=seal), indent=2)+"\n")


if __name__ == "__main__":
    main()
