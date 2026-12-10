#!/usr/bin/env python3
"""Build the preregistered fixed-frame fixture from A causal predictions."""
import argparse
import csv
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", choices=("FusionPortable", "Boreas"))
    parser.add_argument("input", type=Path)
    parser.add_argument("map", type=Path)
    parser.add_argument("baseline_a", type=Path)
    parser.add_argument("preregistration", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    scans = [line.split()[1] for line in (args.input / "scans.tsv").read_text().splitlines() if line.strip()]
    with args.baseline_a.open(newline="") as stream:
        trajectory = {int(row["frame"]): row for row in csv.DictReader(stream)}
    with args.preregistration.open(newline="") as stream:
        probes = [row for row in csv.DictReader(stream) if row["dataset"] == args.dataset]
    if len(probes) != 6:
        raise SystemExit(f"expected six frozen {args.dataset} probes, found {len(probes)}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w") as out:
        for item in probes:
            frame = int(item["frame_index"])
            if frame not in trajectory or frame >= len(scans):
                raise SystemExit(f"pre-registered probe {frame} missing from complete input/A output")
            pose = [float(trajectory[frame][f"pred{i}{j}"]) for i in range(4) for j in range(4)]
            if not all(map(lambda value: value == value and abs(value) < float("inf"), pose)):
                raise SystemExit(f"non-finite A causal prediction at frame {frame}")
            scan = (args.input / scans[frame]).resolve()
            out.write(f"{args.dataset}_{frame} {args.map.resolve()} {scan} ")
            out.write(" ".join(f"{value:.17g}" for value in pose))
            out.write(" AUTO_NATIVE\n")


if __name__ == "__main__":
    main()
