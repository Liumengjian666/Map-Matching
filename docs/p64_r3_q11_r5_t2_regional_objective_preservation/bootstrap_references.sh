#!/usr/bin/env bash
set -euo pipefail
destination=$1
base=4b7e78bb88e58ee4e1752fcaaf9093c6d4811f4d
prior() {
  dir="docs/$1"
  shift
  mkdir -p "$destination/$dir"
  for file in "$@"; do git show "$base:$dir/$file" > "$destination/$dir/$file"; done
}
prior p64_r3_q11_r5_t1_constraint_preserving_theory extract_frames.py experiment.py ndt_model.py selection.py verify_theory.py
prior p64_r3_q11_r5_fusionportable_translational_degeneracy filter_raw_rosbag.py prepare_prefix_replay.py stream_gdrive_7z_rosbag_prefix.py
prior p64_r3_q11_strong_subspace_fine_geometric_discrimination assets.py core.py geometry.py
prior p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling fine.py
prior p64_r3_q11_r3_discriminative_fine_structure model.py match.py
prior p64_r3_q11_r4_map_guided_fine_geometry guided.py surface.py
