"""Run the F0–F4 scale comparison on immutable public-bank trials."""
import json
from pathlib import Path
import shutil
import sys
from time import perf_counter

import numpy as np

from surface import HERE, Bank, cache_file, read_pcd, pcd, rows, write, subsample
from guided import choose
from assets import Q10, R1, public_cases, matrix
from model import extracted,Map
from fine import run as fpfh_run
from match import run as r3_run

FROZEN=Path("/home/jian/p64_r3_q11_r2_ws/run/r2/fixed")
Q3=Path("/home/jian/p64_r3_q3_ws/run")


def info(event,dst,pred):
    dst.mkdir(exist_ok=True,parents=True)
    for f in ("slots.tsv","axis.tsv","base.txt"):
        if (event/f).exists():
            shutil.copy2(event/f,dst/f)
    np.savetxt(dst/"pred.tsv",pred)


def frozen(root):
    out=root/"fixed"
    out.mkdir(exist_ok=True)
    cfg=json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination"/"protocol.json").read_text())
    for c in public_cases(cfg):
        print(c.name,flush=True)
        ws=c.name.startswith("W")
        inp=Q3/c.name[:2]/"scan_35.pcd" if ws else R1/"qualified/input_full"/"scan_0055.pcd"
        raw=read_pcd(c.fine_map)
        if ws:
            tile_dir=root/"tiles_w"/c.name[:2]
            tile_dir.mkdir(exist_ok=True,parents=True)
            view=c.origin[:3,3]-c.offset*c.axis_world
            use=np.linalg.norm(raw-view,axis=1)<8.2
            for suf,res in (("035",.035),("070",.07)):
                p=tile_dir/f"w_{suf}.npz"
                if not p.exists():
                    cache_file(subsample(raw[use],res),view,p)
        else:
            tile_dir=root/"tiles"
            view=c.origin[:3,3]
        fixed=FROZEN/c.name
        if not ws:
            fixed=root/"short/C/r2_55"
        versions=[("070","070"),("035","raw")] if ws else [
            (scale,query) for scale in ("070","035","raw") for query in ("070","raw")]
        for scale,query in versions:
            event=out/c.name/f"{scale}_{query}"
            info(fixed,event,c.origin)
            bank=Bank(sorted(tile_dir.glob(f"*_{scale}.npz")))
            choose(event,inp,bank,query=query,audit=True)
            # W1 uses the exact same map footprint/grid as F2–F4. 7cm
            # sampling in both legacy matchers is the frozen implementation.
            if scale=="070" and query=="070":
                q=np.concatenate([part["p"] for part in bank.tiles])
                target=event/"legacy_target.pcd"
                pcd(target,q)
                desc,secs=extracted(q,view)
                np.savez(event/"legacy_cache.npz",**desc)
                f0=event/"F0"
                f1=event/"F1"
                info(fixed,f0,c.origin);info(fixed,f1,c.origin)
                r3_run(f0,inp,Map(event/"legacy_cache.npz"),arm="D0",audit=False,write_winner=False)
                fpfh_run(f1,inp,target)
            (event/"case.json").write_text(json.dumps(dict(case=c.name,eval_scope="PUBLIC_FROZEN",query=query,
                                                           scale=scale,scan=str(inp)))+"\n")

if __name__=="__main__":
    frozen(Path(sys.argv[1]))
