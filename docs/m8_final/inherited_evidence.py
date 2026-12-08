"""Summarize existing system evidence without rerunning historical algorithms."""
import csv
from pathlib import Path
import sys
import pandas as pd

root=Path(sys.argv[1])
d=root/'docs'
o=d/'m8_final'
items=[]
for x in pd.read_csv(d/'m7_lean/CONTINUOUS_LOCALIZATION_RESULTS.csv').itertuples():
    items.append(dict(dataset='Shield1',scope='full_return',arm=x.arm,scans=x.scans,pairs=x.shared_reference_pairs,
       axial_rmse_m=x.ax_rmse_m,axial_rpe10_m=x.rpe10_ax_rmse_m,position_rmse_m=x.position_rmse_m,
       position_max_m=x.position_max_m,severe_losses=x.severe_loss_runs,loss_duration_s=x.severity_total_observed_s,
       assessment='FAIL_VS_F' if x.arm=='J' else 'MATURE_REFERENCE' if x.arm=='F' else 'LEGACY_TRACKING_FAILURE',
       source='m7_lean/CONTINUOUS_LOCALIZATION_RESULTS.csv'))
for directory,arm,position,axial,scans,loss,duration in [
    ('m4_surface_ndt','G','position_rmse_m','ax_rmse_m','output','severe_loss_runs','sampled_severe_duration_s'),
    ('m4_frontend','H','position_rmse_m','axial_rmse_m','scans','loss_count','loss_duration_s'),
    ('m5_motion','K','position_rmse_m','axial_rmse_m','scans','loss_count','loss_duration_s'),
    ('m6_recovery','R','position_rmse_m','axial_rmse_m','scans','losses','loss_s')]:
    name=f'{directory}/SHORT_WINDOW_RESULTS.csv'
    for row in csv.DictReader((d/name).open()):
        if row['arm']!=arm or row['window'] not in ('early','late'):continue
        items.append(dict(dataset='Shield1',scope=row['window'],arm=arm,scans=row[scans],pairs=row['pairs'],
           axial_rmse_m=row[axial],position_rmse_m=row[position],position_max_m=row['position_max_m'],
           severe_losses=row[loss],loss_duration_s=row[duration],
           assessment='FAIL_VS_F' if row['window']=='late' or arm=='G' else 'SHORT_WINDOW_PASS',source=name))
for row in csv.DictReader((d/'m4_frontend/NORMAL_SCENE_REGRESSION.csv').open()):
    if row['variant']=='normal' and row['area']=='combined' and row['arm'] in {'A','H','J'}:
        items.append(dict(dataset='IILABS',scope='exposed_conditional_normal',arm=row['arm'],scans=row['frames'],
          pairs=row['pairs'],position_rmse_m=row['ate_rmse_m'],position_max_m=row['ate_max_m'],assessment='CONDITIONAL',
          source='m4_frontend/NORMAL_SCENE_REGRESSION.csv'))
ros=pd.read_csv(d/'m7_lean/ROS1_RUNTIME_RESULTS.csv').iloc[0]
items.append(dict(dataset='Shield1',scope='native_rate_ros1_data_only',arm='J',scans=ros.output_messages,
    assessment='PASS_DATA_PATH',output_hz=ros.output_hz,source='m7_lean/ROS1_RUNTIME_RESULTS.csv'))
pd.DataFrame(items).to_csv(o/'SYSTEM_ABLATION_RESULTS.csv',index=False,float_format='%.10g')
