#!/usr/bin/env python3
"""Compare directional pixel slopes from disjoint mapping scan groups."""
from pathlib import Path
import struct

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

out=Path("docs/m3_frozen_map_closure")
assets=Path("/home/jian/shield1_mechanism_ws/run/fixed")
prior_receipt=Path("/home/jian/shield1_mechanism_ws/docs/shield1_mechanism/FROZEN_MAP_RECEIPT.csv")
axis=pd.read_csv(prior_receipt).iloc[0][["axis_x","axis_y","axis_z"]].to_numpy(float)
axis/=np.linalg.norm(axis)
details=pd.concat([
    pd.read_csv("run/early/point_details.csv",dtype={"voxel":"uint64"}),
    pd.read_csv("run/late/point_details.csv",dtype={"voxel":"uint64"}).query("frame>=2524")
])
details["u"]=np.floor(details.u_px).astype(int)
details["v"]=np.floor(details.v_px).astype(int)
pixels=details.groupby(["frame","voxel","u","v"],as_index=False).agg(mid_m=("mid_m","first"),
    average_author_axial=("g_axis","mean"),average_plane_axial=("g_axis_plane","mean"),queries=("point","size"))
seen=set(map(int,pixels.voxel.unique()))
chart=[]
with (assets/"prior_bievr_observed.bin").open("rb") as stream:
    format_header=struct.Struct("<Q16diid")
    while data:=stream.read(format_header.size):
        key,*matrix,rows,cols,mid=format_header.unpack(data)
        stream.seek(12*rows*cols,1)
        if key in seen:
            a=np.array(matrix).reshape((4,4),order="F")[:3,:3]@axis
            chart.append({"voxel":key,"axis_u":a[0],"axis_v":a[1],"axis_z":a[2]})
chart=pd.DataFrame(chart).astype({"voxel":"uint64"})
pixels=pixels.merge(chart,on="voxel",validate="many_to_one")
raw=pd.read_csv(assets/"repeatability_raw.csv",dtype={"voxel":"uint64"})
raw=raw.query("voxel in @seen").loc[:,["voxel","u","v","height_A_m","height_B_m"]]
for name,du,dv in (("center",0,0),("left",-1,0),("right",1,0),("down",0,-1),("up",0,1)):
    neighbor=raw.copy()
    neighbor.u-=du
    neighbor.v-=dv
    pixels=pixels.merge(neighbor.rename(columns={f"height_{g}_m":f"{name}_{g}" for g in "AB"}),
                        on=["voxel","u","v"],how="left",validate="many_to_one")
for group in "AB":
    pixels[f"slope_{group}"]=(((pixels.right_A-pixels.left_A) if group=="A" else (pixels.right_B-pixels.left_B))
        *pixels.axis_u+((pixels.up_A-pixels.down_A) if group=="A" else (pixels.up_B-pixels.down_B))*pixels.axis_v)/.1
    pixels[f"gradient_{group}"]=pixels.axis_z-pixels[f"slope_{group}"]
cols=["slope_A","slope_B","center_A","center_B"]
common=pixels.dropna(subset=cols).copy()
summary=[]
for frame,g in pixels.groupby("frame"):
    ab=common[common.frame==frame]
    p=ab.slope_A
    q=ab.slope_B
    active=(abs(p)>1e-8)&(abs(q)>1e-8)
    summary.append(dict(frame=frame,unique_query_pixels=len(g),paired_center_pixels=g.center_A.notna().sum(),
        paired_5_center_stencil_pixels=len(ab),nonzero_both=int(active.sum()),
        median_center_difference_m=abs(ab.center_B-ab.center_A).median() if len(ab) else np.nan,
        slope_spearman=p.corr(q,method="spearman") if len(ab)>1 else np.nan,
        slope_sign_agreement=((p[active]*q[active])>0).mean() if active.any() else np.nan,
        slope_median_abs_difference=abs(p-q).median() if len(ab) else np.nan))
pd.DataFrame(summary).to_csv(out/"SHIELD1_DIRECTION_REPEATABILITY.csv",index=False,float_format="%.10g")
fig,axes=plt.subplots(1,2,figsize=(9,4.4),layout="constrained")
for frame,g in common.groupby("frame"):
    axes[0].scatter(g.slope_A,g.slope_B,s=5,alpha=.3,label=str(frame))
axes[0].set(xlabel="Axial tangent slope, group A",ylabel="Axial tangent slope, group B")
axes[0].legend(markerscale=2,ncol=2,title="Scan")
g=common[common.frame==75]
m=axes[1].scatter(g.mid_m*1000,abs(g.slope_A-g.slope_B),c=abs(g.center_A-g.center_B)*1000,s=8,cmap="viridis")
fig.colorbar(m,ax=axes[1],label="Common center height difference [mm]")
axes[1].set(xlabel="Frozen map MID [mm]",ylabel="Absolute tangent slope difference",title="Early scan 75")
fig.savefig(out/"SHIELD1_MAP_ATTRIBUTE_REPEATABILITY.png",dpi=155)
