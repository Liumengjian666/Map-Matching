"""Read public references in their published coordinates, with no pose or clock fit."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

p=argparse.ArgumentParser(description=__doc__)
for name in ("scans","official","paloc","out"):
    p.add_argument(name,type=Path)
a=p.parse_args()
scans=list(csv.DictReader(a.scans.open()))
header=np.array([int(x["header_ns"]) for x in scans])*1e-9
duration=np.array([float(x["point_span_ms"]) if x["status"]=="PLAUSIBLE" else np.nan for x in scans])*1e-3
good=np.isfinite(duration)
data={name:np.loadtxt(getattr(a,name)) for name in ("official","paloc")}
rows=[]
for name,d in data.items():
    t=d[:,0]
    assert (np.diff(t)>0).all()
    for label,stamp in (("published_header",header),("header_plus_plausible_span",header[good]+duration[good])):
        j=np.clip(np.searchsorted(stamp,t),1,len(stamp)-1)
        choose=np.where(abs(stamp[j-1]-t)<abs(stamp[j]-t),j-1,j)
        lag=t-stamp[choose]
        keep=(t>=stamp[0])&(t<=stamp[-1])&(abs(lag)<.05)
        rows.append(dict(reference=name,check=label,points=len(t),matched=int(keep.sum()),
                         median_signed_ms=1000*np.median(lag[keep]),p95_abs_ms=1000*np.percentile(abs(lag[keep]),95),
                         x_rms_m="",yz_rms_m="",rotation_rms_deg="",rpe_translation_rms_m="",rpe_rotation_rms_deg=""))
x,y=data["official"],data["paloc"]
valid=(x[:,0]>=y[0,0])&(x[:,0]<=y[-1,0])
x=x[valid]
t=x[:,0]
context=np.clip(np.searchsorted(y[:,0],t),1,len(y)-1)
near=np.minimum(t-y[context-1,0],y[context,0]-t)
valid=near<.05
x=x[valid];t=x[:,0]
origin=t[0]
other=np.column_stack([np.interp(t-origin,y[:,0]-origin,y[:,i]) for i in (1,2,3)])
R1=Rotation.from_quat(x[:,4:]);R2=Slerp(y[:,0]-origin,Rotation.from_quat(y[:,4:]))(t-origin)
delta=x[:,1:4]-other
end=np.searchsorted(t,t+1)
i=np.flatnonzero((end<len(t))&(t[np.minimum(end,len(t)-1)]-t<1.15))
j=end[i]
d1=R1[i].inv().apply(x[j,1:4]-x[i,1:4]);d2=R2[i].inv().apply(other[j]-other[i])
r1=R1[i].inv()*R1[j];r2=R2[i].inv()*R2[j]
def rms(a):
    a=np.asarray(a)
    return np.sqrt(np.mean(a*a if a.ndim==1 else np.sum(a*a,axis=1)))
rows.append(dict(reference="official_vs_paloc",check="unfitted_published_pose_difference",points=len(x),matched=len(x),
                 median_signed_ms="",p95_abs_ms="",x_rms_m=rms(delta[:,0]),yz_rms_m=rms(delta[:,1:]),
                 rotation_rms_deg=rms((R1.inv()*R2).magnitude()*180/np.pi),
                 rpe_translation_rms_m=rms(d1-d2),rpe_rotation_rms_deg=rms((r1.inv()*r2).magnitude()*180/np.pi)))
with a.out.open("w",newline="") as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n");w.writeheader();w.writerows(rows)
