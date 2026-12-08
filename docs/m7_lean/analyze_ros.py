#!/usr/bin/env python3
"""Check the real ROS1 data path against the selected offline J trajectory."""
from pathlib import Path
import json
import sys
import numpy as np
import pandas as pd

root=Path(sys.argv[1]).resolve()
live=root/'run/ros_live'
out=root/'docs/m7_lean'
events=pd.read_csv(live/'observer.csv')
online=pd.read_csv(live/'J.csv',float_precision='round_trip')
offline=pd.read_csv(root/'run/full/J.csv',float_precision='round_trip')
receipt=pd.read_csv(live/'receipt.csv').iloc[0]
resources=pd.read_csv(live/'resources.csv')
inputs=events[events.kind.eq('input')]
outputs=events[events.kind.eq('output')]
np.testing.assert_array_equal(online.stamp_ns,outputs.scan_end_ns)
assert online.stamp_ns.is_unique and offline.stamp_ns.is_unique
assert online.corrections.between(0,1).all()
assert online.frame.tolist()==list(range(len(online)))
merged=online.merge(offline,on='stamp_ns',suffixes=('_ros','_offline'),validate='one_to_one')
fields=['x','y','z','qx','qy','qz','qw','h_attempt','h_result','h_reason','corrections','selected','effective']
same=np.ones(len(merged),dtype=bool)
for key in fields:
    same &= merged[key+'_ros'].to_numpy()==merged[key+'_offline'].to_numpy()

lag=online.lag_ms
arrival=(outputs.observer_wall_ns-outputs.publisher_wall_ns)*1e-6
sim=(outputs.scan_end_ns-outputs.scan_end_ns.iloc[0])*1e-9
def wall_rate(data):
    return (len(data)-1)*1e9/(data.observer_wall_ns.iloc[-1]-data.observer_wall_ns.iloc[0])
def last_rate(data):
    return wall_rate(data.iloc[-min(len(data),601):])
late_lag=lag.iloc[-min(len(lag),600):]
median0=lag.iloc[:min(len(lag),600)].median()
median1=late_lag.median()
row=dict(variant='J',input_messages=len(inputs),output_messages=len(outputs),processed_scans=len(online),
    input_hz=wall_rate(inputs),output_hz=wall_rate(outputs),output_hz_last_60s=last_rate(outputs),
    sensor_output_hz=(len(sim)-1)/sim.iloc[-1],
    core_median_ms=online.core_ms.median(),core_p95_ms=online.core_ms.quantile(.95),core_max_ms=online.core_ms.max(),
    callback_median_ms=online.callback_wall_ms.median(),callback_p95_ms=online.callback_wall_ms.quantile(.95),
    callback_max_ms=online.callback_wall_ms.max(),ros_publish_p95_ms=online.ros_publish_ms.quantile(.95),
    bag_clock_lag_median_ms=lag.median(),bag_clock_lag_p95_ms=lag.quantile(.95),bag_clock_lag_max_ms=lag.max(),
    first_60s_lag_median_ms=median0,last_60s_lag_median_ms=median1,
    observer_receive_p95_ms=arrival.quantile(.95),
    max_sync_queue_inside_engine=int(receipt.peak_pending),max_pending_at_output=int(outputs.sync_pending.max()),
    pending_at_end=int(receipt.pending),
    resident_peak_kib=int(resources.peak_rss_kib.max()),
    cumulative_cpu_last_pct=resources.cumulative_cpu_pct.iloc[-1],
    exact_pose_and_decision_matches=int(same.sum()),
    max_position_delta_vs_offline_m=float(np.linalg.norm(
       merged[['x_ros','y_ros','z_ros']].to_numpy()-merged[['x_offline','y_offline','z_offline']].to_numpy(),axis=1).max()))
# Allow jitter in the wall clock while checking all eligible outputs and the end of the stream.
row['data_path_status']='PASS' if (len(online)==len(offline)==same.sum() and row['output_hz']>=9.9
    and row['output_hz_last_60s']>=9.9 and row['pending_at_end']<=1 and median1-median0<100) else 'FAIL'
pd.DataFrame([row]).to_csv(out/'ROS1_RUNTIME_RESULTS.csv',index=False,float_format='%.10g')
events.to_csv(out/'ROS1_OBSERVER.csv.gz',index=False,compression={'method':'gzip','mtime':0})
resources.to_csv(out/'ROS1_RESOURCES.csv',index=False,float_format='%.10g')
topics=(live/'visual_topics.txt').read_text().splitlines()
(out/'ROS1_VISUAL_TOPICS.txt').write_text('\n'.join(line.rstrip() for line in topics).rstrip()+'\n')
(out/'ROS1_RECEIPT.csv').write_text((live/'receipt.csv').read_text())
p=out/'results.json'
data=json.loads(p.read_text())
data['ros1']=row
p.write_text(json.dumps(data,indent=2,default=lambda v:v.item(),allow_nan=False)+'\n')
print(pd.DataFrame([row]).to_string(index=False))
