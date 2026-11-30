"""Bind versioned Q11 code without modifying its checkout."""
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
PRIOR = HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination"
sys.path.insert(0, str(PRIOR))

from assets import (Q8, Q10, Q10B, R1, Case, matrix, pcd, public_cases, read_pcd, rows,
                    vector, write)
from core import blocks, chart, delta, rows_at_source, transform, voxel, quota_random
from run import digest

CONFIG = json.loads((HERE/"protocol.json").read_text())
PARENT = Path("/home/jian/p64_r3_q11_ws/run/q11")
