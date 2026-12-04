"""Run the T4 comparison with one process at a time for wall-clock attribution."""
import argparse
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"p64_r3_q11_r5_t3_strong_fine_coupling"))
import run_causal

run_causal.MODES=dict({arm:"T4_"+arm for arm in "BCDEFG"},A="OFF")
p=argparse.ArgumentParser(description=__doc__)
for key in ("binary","input","target","tile","output"):
    p.add_argument(key,type=Path)
p.add_argument("arms",nargs="+",choices=list(run_causal.MODES))
a=p.parse_args()
for arm in a.arms:
    run_causal.run(a,arm)
