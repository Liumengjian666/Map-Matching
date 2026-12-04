"""Score explicit published-reference origin hypotheses without fitting a world transform."""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from fixture import call,case_file,pose,records,write


def run(a):
    history={int(r["frame"]):r for r in records(a.trajectory)}
    refs={name:np.loadtxt(a.assets/f"{name}_corridor_day.txt") for name in ("official","paloc")}
    r_il=Rotation.from_quat([.004028,-.002505,.003725,.999982])
    t_il=np.array([-.037354,.006824,-.020190])
    a.output.mkdir(parents=True,exist_ok=True)
    tests=[]
    for frame in a.frames:
        scan=(a.heldout if frame>=2000 else a.development)/f"scan{frame}.pcd"
        row=history[frame]
        stamp=int(row["stamp_ns"])/1e9
        native=pose(row,"ndt")
        jobs=[("NATIVE","N","-",native)]
        hypotheses=[]
        for name,document in refs.items():
            index=int(np.argmin(abs(document[:,0]-stamp)))
            z=document[index]
            dt=z[0]-stamp
            if abs(dt)>.05:
                continue
            r=Rotation.from_quat(z[4:])
            for hypothesis in ("WORLD_IS_MAP_AND_LIDAR_ORIGIN","WORLD_IS_MAP_AND_IMU_ORIGIN"):
                x=np.r_[z[1:4],r.as_euler("XYZ")] if "LIDAR_ORIGIN" in hypothesis else np.r_[
                    z[1:4]+r.apply(t_il),(r*r_il).as_euler("XYZ")]
                key=f"{name}.{hypothesis}"
                jobs.append((key,"N","-",x))
                hypotheses.append((key,name,hypothesis,dt,x,r))
        path=a.output/"reference_cases.txt"
        case_file(path,jobs)
        values,_=call(a,scan,path,"score")
        for key,name,hypothesis,dt,x,r in hypotheses:
            tests.append(dict(frame=frame,reference=name,hypothesis=hypothesis,
                published_minus_header_ms=1e3*dt,native_score_ratio=values[key][0]/values["NATIVE"][0],
                hypothesis_to_native_distance_m=np.linalg.norm(x[:3]-native[:3]),
                hypothesis_to_native_rotation_deg=np.degrees((Rotation.from_euler("XYZ",x[3:]).inv() *
                                                             Rotation.from_euler("XYZ",native[3:])).magnitude()),
                fitted_pose="NONE",evidence_type="MAP_OBJECTIVE_ONLY"))
    write(a.output/"REFERENCE_FRAME_HYPOTHESES.csv",tests)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","trajectory","assets","development","heldout","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frames",nargs="+",type=int)
    run(p.parse_args())
