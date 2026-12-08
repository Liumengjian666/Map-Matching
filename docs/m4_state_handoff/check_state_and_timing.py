#!/usr/bin/env python3
"""Check handoff invariants and ensure short and full runs use the same initial state."""
import json
from pathlib import Path
import sys
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

docs,short,full=map(Path,sys.argv[1:])
snapshot=json.loads((docs/'INITIAL_STATE_SNAPSHOT.json').read_text())
history=pd.read_csv(short/'author_motion.csv',header=None,sep=r'\s+')
author=pd.read_csv(short/'W1.csv')
trace=pd.read_csv(short/'W2/F.csv')
returned=pd.read_csv(full/'F.csv')
assert np.array_equal(trace.stamp_ns,returned.stamp_ns.iloc[:len(trace)])
for c in ('x','y','z','qx','qy','qz','qw','pred_x','pred_y','pred_z','vx','vy','vz','corrections'):
    assert np.allclose(trace[c],returned[c].iloc[:len(trace)],atol=1e-7,rtol=0),c
assert (short/'W2/common_state.txt').read_bytes()==(full/'common_state.txt').read_bytes()
snapshot_time=snapshot['state_ns']
assert snapshot_time==int(history[0].iloc[-1])==snapshot['latest_map_observation_ns']
assert snapshot_time==snapshot['synchronized_last_imu_ns']<int(trace.stamp_ns.iloc[0])
assert history[0].is_unique and history[0].is_monotonic_increasing
assert np.isclose(np.linalg.norm(snapshot['q_W_I_xyzw']),1)
G=np.array(snapshot['gravity_compensation_W_m_per_s2'])
source=G/np.linalg.norm(G)
target=np.array([0,0,1])
cross=np.cross(source,target)
sine=np.linalg.norm(cross)
cosine=source@target
assert cosine>0 and sine>0
Q=Rotation.from_rotvec(cross/sine*np.arctan2(sine,cosine))
assert np.allclose(Q.apply(G),[0,0,9.80665],atol=1e-8)
at_fork=author.loc[author.stamp_ns==trace.stamp_ns.iloc[0]].iloc[0]
delta=np.linalg.norm(at_fork[['pred_x','pred_y','pred_z']].to_numpy()-
                     trace.iloc[0][['pred_x','pred_y','pred_z']].to_numpy())
report=dict(handoff_strictly_before_fork=True,short_and_full_f_identical=True,
    timestamp_delta_ns=int(trace.stamp_ns.iloc[0])-snapshot_time,
    author_and_ukf_first_prediction_position_difference_m=float(delta),
    gravity_rotation_deg=float(np.degrees(Q.magnitude())),gravity_U_m_per_s2=(-Q.apply(G)).tolist(),
    history_samples=len(history))
(docs/'HANDOFF_INVARIANTS.json').write_text(json.dumps(report,indent=2)+'\n')
print(report)
