"""Compare map neighborhoods at the frozen first diagnostic predictions."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

root=Path(sys.argv[1])
path=Path('/home/jian/shield1_mechanism_ws/run/fixed/prior_ndt_15cm.pcd')
with path.open('rb') as data:
    while data.readline().strip()!=b'DATA binary':
        if not data.peek(1): raise RuntimeError('Expected frozen binary xyz PCD')
    map_points=np.frombuffer(data.read(),np.float32).reshape(-1,3)
index=cKDTree(map_points)
trace=pd.read_csv(root/'run/v1_fixed/R.csv')
events=pd.read_csv(root/'run/v1_fixed/recovery_events.csv')
rows=[]
for frame in trace[trace.frame.isin(events.frame)].itertuples():
    position=[frame.pred_x,frame.pred_y,frame.pred_z]
    velocity=np.array([frame.pred_vx,frame.pred_vy,frame.pred_vz])
    speed=np.linalg.norm(velocity)
    for radius in (8,16):
        points=map_points[index.query_ball_point(position,radius)]
        eigen,vectors=np.linalg.eigh(np.cov(points.T,bias=True))
        axis=vectors[:,-1]
        rows.append(dict(frame=frame.frame,radius_m=radius,neighbors=len(points),large_over_middle=eigen[2]/eigen[1],
            e0=eigen[0],e1=eigen[1],e2=eigen[2],axis_x=axis[0],axis_y=axis[1],axis_z=axis[2],
            speed_mps=speed,motion_alignment=abs(axis@velocity)/speed if speed else np.nan))
pd.DataFrame(rows).to_csv(root/'docs/m6_recovery/MAP_AXIS_AUDIT.csv',index=False,float_format='%.10g')
