#!/usr/bin/env python3
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

root=Path(sys.argv[1])
axis=np.array([.975002,.22058,-.0267369])
axis/=np.linalg.norm(axis)
cross=np.cross([0,0,1],axis)
fig,axes=plt.subplots(1,2,figsize=(13,5),layout='constrained')
for ax,frame in zip(axes,(75,2548)):
    p=pd.read_csv(root/'run/geometry'/f'support_{frame}.csv')
    m=p[['x','y','z']].to_numpy()
    origin=np.median(m,axis=0)
    states=[(p.coarse_leaves.eq(0),'No coarse support','gray'),
            (p.coarse_leaves.gt(0)&p.replaced.eq(0),'Native leaves only','tab:blue'),
            (p.replaced.eq(1),'Fine replacement admitted','tab:orange')]
    for use,label,color in states:
        x=m[use]-origin
        ax.scatter(x@axis,x@cross,s=3,label=f'{label} ({len(x)})',c=color)
    surface=p.loc[p.replaced.eq(1),['surface_x','surface_y','surface_z']].to_numpy()-origin
    ax.scatter(surface@axis,surface@cross,s=1,c='black',alpha=.15,label='Fine surface samples')
    ax.set(title=f'Shield1 frame {frame}, causal F seed',xlabel='Axial offset (m)',ylabel='Transverse offset (m)')
    ax.legend(fontsize=7)
fig.savefig(root/'docs/m4_surface_ndt/SHIELD1_GEOMETRIC_SUPPORT.png',dpi=160)
