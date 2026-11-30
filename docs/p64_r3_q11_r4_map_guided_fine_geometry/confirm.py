"""Re-score the final quota and signed-offset definitions over the same fixed banks."""
from pathlib import Path
import sys
import json

from surface import Bank
from guided import choose

if __name__=="__main__":
    p=Path(sys.argv[1])
    for md in sorted((p/"fixed").glob("*/*/case.json")):
        a=json.loads(md.read_text())
        root= p/"tiles_w"/a["case"][:2] if a["case"].startswith("W") else p/"tiles_exact"
        bank=Bank(sorted(root.glob(f"*_{a['scale']}.npz")))
        # F0/F1 files remain the frozen same-grid reruns.
        choose(md.parent,Path(a["scan"]),bank,query=a["query"],audit=True)
        print(md.parent,flush=True)
