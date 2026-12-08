#!/usr/bin/env python3
from pathlib import Path
import sys
import numpy as np
import pandas as pd

live,offline,out=map(Path,sys.argv[1:])
events=pd.read_csv(live/'observer.csv')
streams=pd.read_csv(live/'F.csv')
offline=pd.read_csv(offline/'F.csv')
resources=pd.read_csv(live/'resources.csv')
incoming=events[events.kind=='input']
outputs=events[events.kind=='output']
merged=streams.merge(offline,on='stamp_ns',suffixes=('_ros','_offline'),validate='one_to_one')
t=(outputs.scan_end_ns-outputs.scan_end_ns.iloc[0])*1e-9
output_wall=(outputs.observer_wall_ns-outputs.observer_wall_ns.iloc[0])*1e-9
input_wall=(incoming.observer_wall_ns-incoming.observer_wall_ns.iloc[0])*1e-9
pos=np.stack([merged[c+'_ros']-merged[c+'_offline'] for c in 'xyz'],axis=1)
lag=streams.lag_ms
row=dict(arm='F',input_messages=len(incoming),output_messages=len(outputs),csv_scans=len(streams),
    input_hz_wall=(len(incoming)-1)/input_wall.iloc[-1],
    output_hz_wall=(len(outputs)-1)/output_wall.iloc[-1],
    output_hz_sensor=(len(outputs)-1)/t.iloc[-1],matched_offline_scan_count=len(merged),
    max_position_delta_offline_m=np.linalg.norm(pos,axis=1).max(),
    max_sync_queue=outputs.sync_pending.max(),last_observed_sync_queue=outputs.sync_pending.iloc[-1],
    bag_clock_lag_median_ms=lag.median(),bag_clock_lag_p95_ms=lag.quantile(.95),bag_clock_lag_max_ms=lag.max(),
    core_median_ms=streams.core_ms.median(),core_p95_ms=streams.core_ms.quantile(.95),
    callback_e2e_p95_ms=streams.callback_wall_ms.quantile(.95),peak_localizer_resident_kib=resources.peak_rss_kib.max(),
    last_cumulative_localizer_cpu_pct=resources.cumulative_cpu_pct.iloc[-1])
pd.DataFrame([row]).to_csv(out/'ROS1_RUNTIME_RESULTS.csv',index=False,float_format='%.10g')
print(row)
