#!/usr/bin/env python3
"""Create candidate fixtures without opening any evaluation reference files."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from map_assets import write_pcd


def rows(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def as_pose(row, prefix):
    return np.asarray([float(row[f"{prefix}{i}{j}"]) for i in range(4) for j in range(4)]).reshape(4, 4)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, out = args.root, args.output
    out.mkdir(parents=True, exist_ok=True)
    t12 = root / "p64_r3_q11_r5_t12_ws/run"
    t13 = root / "p64_r3_q11_r5_t13_ws/run"
    t6 = root / "p64_r3_q11_r5_ws/run/t6_incremental"
    m1 = root / "m1_r1_ws/run/runs"
    legacy = root / "p64_r3_q2_ws/docs"
    fixture = []
    index = []

    def record(case, map_name, path, resolution, scan, mode, patch, bank, stamp):
        for label, matrix in bank:
            if not np.isfinite(matrix).all():
                raise ValueError((case, label))
            index.append([case, map_name, resolution, label, stamp, *matrix.flatten()])
        fixture.append([map_name, resolution, case, mode, path, scan, patch, len(bank),
                        *[word for name, pose in bank for word in [name, *pose.flatten()]]])

    source = t12 / "enwide_full_input_v2"
    scans = (source / "scans.tsv").read_text().splitlines()
    track = rows(m1 / "M0_ENWIDE/trajectory.csv")
    profiles = rows(t13 / "profiles_aux.csv")
    for j in [199, 221, 223, 244, 249, 586]:
        stamp, filename = scans[j].split()
        if track[j]["stamp_ns"] != stamp:
            raise ValueError("ENWIDE frame timestamp")
        bank = [("seed", as_pose(track[j], "pred")), ("native", as_pose(track[j], "ndt"))]
        third = [row for row in profiles if int(row["frame"]) == j and row["profile"] in
                 {"D0_PROFILE", "D0_FULL"} and row["axis"].startswith("PHYSICAL")]
        for row in third:
            u = float(row["u_m"])
            if abs(u) < .19 or abs(u / .4 - round(u / .4)) > .001:
                continue
            name = f'{row["axis"]}_{u:+.2f}'
            if any(label == name for label, _ in bank):
                continue
            matrix = np.fromstring(row["pose"], sep=";").reshape(4, 4)
            bank.append((name, matrix))
        if len(bank) == 2:
            # Keep native pose in the candidate set and submit a separate bounded M2 bank.
            auto = [("seed_auto", bank[0][1]), bank[1]]
        else:
            auto = bank
        for name, target, resolutions, patch in [
            ("raw15", t12 / "enwide_full_target/map.pcd", [1.], "NONE"),
            ("aux15", t12 / "enwide_survey_aided/target/map.pcd", [1., .5, .25], out.parent / "map/structures.pcd"),
            ("annular15", t12 / "enwide_survey_aided/target/map.pcd", [1.], out.parent / "map_ring/structures.pcd"),
            ("annular5", out.parent / "map_ring/union_5cm.pcd", [.5, .25], out.parent / "map_ring/structures.pcd"),
        ]:
            for res in resolutions:
                record(f"ENWIDE{j}", name, target, res, source / filename, "RAW", patch, auto, stamp)
    for j in (1350, 4215):
        data = rows(t6 / f"poses/final{j}.csv")
        bank = []
        for row in data:
            u = float(row["u_m"])
            if row["kind"] not in {"A", "B_HISTORICAL"} and abs(u / .4 - round(u / .4)) > .001:
                continue
            pose = np.eye(4)
            pose[:3, :3] = Rotation.from_euler("XYZ", [float(row[k]) for k in ("rx", "ry", "rz")]).as_matrix()
            pose[:3, 3] = [float(row[k]) for k in ("x", "y", "z")]
            bank.append((f'{row["kind"]}_{u:+.2f}', pose))
        for geo in ("TARGET", "RAW"):
            xyz = np.load(t6 / f"maps/{geo}.npy", mmap_mode="r")
            center = np.array([matrix[:3, 3] for _, matrix in bank])
            xyz = xyz[:, :3]
            valid = ((xyz > center.min(axis=0)-17) & (xyz < center.max(axis=0)+17)).all(axis=1)
            target = out / f"fusion{j}_{geo}.pcd"
            subset = xyz[valid]
            write_pcd(target, np.column_stack([subset, np.zeros(len(subset))]))
            for res in (1., .5, .25):
                record(f"FUSION{j}", geo, target, res, t6 / f"scans/comp{j}.pcd", "RAW", "NONE", bank, "")
    hmanifest = rows(legacy / "p64_r3_q1_observation_contribution/sample_manifest.csv")
    hposes = rows(legacy / "p64_r3_q2_multi_hypothesis_geometry/full_candidate_manifest.csv")
    legacy_native = root / "p64_r3_q2_ws/run/native"
    legacy_target = out / "legacy_target.pcd"
    xyz = np.fromfile(legacy_native / "filtered_map_xyz.bin", dtype="<f4").reshape(-1, 3)
    write_pcd(legacy_target, np.column_stack([xyz, np.zeros(len(xyz))]))
    for row in hmanifest:
        case = row["frame"]
        if case not in {"H307", "H515", "H309"}:
            continue
        bank = [(p["candidate_id"], as_pose(p, "T")) for p in hposes if p["frame"] == case]
        xyz = np.fromfile(legacy_native / f"{case}_filtered_source_xyz.bin", dtype="<f4").reshape(-1, 3)
        source = out / f"{case}_legacy_source.pcd"
        write_pcd(source, np.column_stack([xyz, np.zeros(len(xyz))]))
        record(case, "legacy", legacy_target, 1., source, "PRE", "NONE", bank, "")
    j = 30
    source = root / "p64_r3_q11_r5_t11_ws/run/assets/turn/full"
    stamp, scan = (source / "scans.tsv").read_text().splitlines()[j].split()
    pose = rows(m1 / "M0_turn/trajectory.csv")[j]
    if pose["stamp_ns"] != stamp:
        raise ValueError("IILABS frame timestamp")
    record("IILABS_turn30", "normal", t13 / "iilabs_map/map.pcd", 1., source / scan, "RAW", "NONE",
           [("seed", as_pose(pose, "pred")), ("native", as_pose(pose, "ndt"))], stamp)
    with (out / "bank.tsv").open("w") as file:
        for name, res, case, *row in sorted(fixture):
            print(case, name, res, *row, file=file)
    with (out / "candidate_provenance.csv").open("w") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["case", "map", "resolution", "candidate", "stamp_ns",
                         *[f"pose{i}{j}" for i in range(4) for j in range(4)]])
        writer.writerows(index)


if __name__ == "__main__":
    main()
