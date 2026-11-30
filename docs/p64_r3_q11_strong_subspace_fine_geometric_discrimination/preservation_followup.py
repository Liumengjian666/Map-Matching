"""Single-factor follow-up after the whitened/tile arm lost strong information."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from assets import HERE, public_cases, read_pcd, vector, write
from core import Native, blocks, bounded_search, delta, protected, rows_at_source, sweep6, transform
from geometry import Geometry
from run import axes, geometry_pairs


def main(library, out):
    cfg = json.loads((HERE/"protocol.json").read_text())
    scale = cfg["geometry_scale_m_per_rad"]
    limit = np.full(5, cfg["strong_bound_m_equivalent_per_coordinate"])
    out.mkdir(exist_ok=True, parents=True)
    poses = []
    for case in public_cases(cfg):
        p = read_pcd(case.scan)
        q = read_pcd(case.fine_map)
        w0 = transform(p,case.origin)
        margin = 1.6 + np.linalg.norm(p, axis=1).max()*.12
        q = q[((q >= w0.min(0)-margin) & (q <= w0.max(0)+margin)).all(1)]
        n, good = geometry_pairs(p, Geometry(q), case.origin, cfg["geometry_correspondence_m"])
        J = rows_at_source(p,n,case.origin,scale) * good[:,None]
        _, S, weak = axes(J[good],case,scale)
        bank = {"PROTECTED":protected(J,S,blocks(p,cfg["spatial_block_m"]),len(p)//2),
                "GELFAND_TYPE":sweep6(J,np.column_stack([weak,S]),len(p)//2)}
        native = Native(library,case.target,case.scan)
        for label, select in bank.items():
            native.select(select)
            tic = perf_counter()
            def t_at(v,u=0.):
                return case.origin @ delta(S@v + weak*u,scale)
            v, _, count = bounded_search(lambda v_: -native.score(t_at(v_))[0], np.zeros(5),
                                          (-limit,limit), cfg["strong_steps_m_equivalent"])
            for u in cfg["weak_offsets_m_equivalent"]:
                pose = t_at(v,u)
                _, n_assoc = native.score(pose)
                poses.append(dict(case=case.name, arm=label, chart_u=u, pose=vector(pose),
                                  associated=n_assoc, count=len(select), qualified=n_assoc>=max(12,int(.2*len(select))),
                                  fixed_evaluations=count if u==0 else "",elapsed_s=perf_counter()-tic))
        native.close()
    write(out/"STRONG_SOLVER_MASK_FOLLOWUP_BLIND.csv",poses)


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("library",type=lambda v:Path(v).resolve())
    parser.add_argument("output",type=Path)
    a=parser.parse_args()
    main(a.library,a.output)
