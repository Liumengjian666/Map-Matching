"""Sensitivity across fixed time and pose-origin hypotheses, without trajectory fitting."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

p=argparse.ArgumentParser(description=__doc__)
for x in ("replays","audit","official","paloc","output"):p.add_argument(x,type=Path)
a=p.parse_args()
def records(f):
    with f.open() as src:return list(csv.DictReader(src))
span={int(r["header_ns"]):float(r["point_span_ms"])*.001 for r in records(a.audit) if r["status"]=="PLAUSIBLE"}
tracks={k:np.loadtxt(getattr(a,k)) for k in ("official","paloc")}
r_il=Rotation.from_quat([.004028,-.002505,.003725,.999982])
t_il=np.array([-.037354,.006824,-.020190])
paloc_r=Rotation.from_matrix(np.array([[.9999765,-.0023318,-.0064528],[.0022921,.9999785,-.0061474],[.0064670,.0061325,.9999603]]))
paloc_t=np.array([-.036897,.00787575,-.0228079])
def norm(v):return np.sqrt(np.mean(np.sum(v*v,axis=-1)))
rows=[]
for file in sorted(a.replays.glob("*/STATE_0/*/trajectory.csv")):
    if file.parent.name not in ("A","F"):continue
    data=records(file)
    if not data:continue
    n=np.array([int(r["stamp_ns"]) for r in data])
    t=n*1e-9
    x=np.array([[[float(r[f"state{i}{j}"]) for j in range(4)] for i in range(4)] for r in data])
    for name,y in tracks.items():
        for tail in (False,True):
            start=y[0,0]
            query=t+np.array([span.get(i,np.nan) for i in n]) if tail else t.copy()
            j=np.clip(np.searchsorted(y[:,0],query),1,len(y)-1)
            legal=np.isfinite(query)&(query>=y[0,0])&(query<=y[-1,0])&(y[j,0]-y[j-1,0]<=.22)
            dt=query[legal]-start
            if len(dt)<2:continue
            p_ref=np.stack([np.interp(dt,y[:,0]-start,y[:,k]) for k in range(1,4)],axis=1)
            rot_reference=Slerp(y[:,0]-start,Rotation.from_quat(y[:,4:]))(dt)
            x1=x[legal,:3,3];r1=Rotation.from_matrix(x[legal,:3,:3])
            ports=n[legal]
            good=np.flatnonzero(np.diff(ports)<130000000)
            for imu in (False,True):
                source_r,source_t=(paloc_r,paloc_t) if name=="paloc" else (r_il,t_il)
                q=p_ref+rot_reference.apply(source_t) if imu else p_ref
                rot=rot_reference*source_r if imu else rot_reference
                d=x1-q
                err=(rot.inv()*r1).magnitude()*180/np.pi
                d1=r1[good].inv().apply(x1[good+1]-x1[good])
                d2=rot[good].inv().apply(q[good+1]-q[good])
                delta1=r1[good].inv()*r1[good+1];delta2=rot[good].inv()*rot[good+1]
                dr=(delta2.inv()*delta1).magnitude()*180/np.pi
                rows.append(dict(window=file.parents[2].name,arm=file.parent.name,reference=name,
                    time_hypothesis="HEADER_PLUS_SPAN" if tail else "HEADER",
                    file_origin_hypothesis="IMU_TO_LIDAR" if imu else "LIDAR",map_relation="IDENTITY_HYPOTHESIS",
                    samples=len(d),ape_rms_m=norm(d),x_rms_m=norm(d[:,:1]),yz_rms_m=norm(d[:,1:]),
                    rotation_rms_deg=np.sqrt(np.mean(err**2)),
                    consecutive_rpe_rms_m=norm(d1-d2) if len(good) else "",
                    consecutive_rpe_rotation_rms_deg=np.sqrt(np.mean(dr**2)) if len(good) else "",
                    status="CONDITIONAL_SENSITIVITY_ONLY"))
if rows:
    with a.output.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n");w.writeheader();w.writerows(rows)
