"""Freeze time coverage and evaluate shared native position reference without return alignment."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
from evo.core.sync import matching_time_indices

OUTBOUND = 1706671529700000000
START = 1706671544699506000
WARM = 1706671529200000000
TOLERANCE = .06

def fit(x, y):
    u, sv, vt = np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)))
    r=vt.T@np.diag([1.,1.,np.linalg.det(vt.T@u.T)])@u.T
    return r,y.mean(0)-r@x.mean(0),sv

def initial(root):
    historical=root/'../shield1_mechanism_ws'
    pub=Path('/home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt')
    gt=np.loadtxt(pub)
    prefix=np.loadtxt(historical/'run/prefix/trajectory.tum')
    seed=prefix[prefix[:,0]<=WARM*1e-9][-1]
    np.savetxt(root/'run/anchor.txt',seed[None,:],fmt='%.12f')
    times=pd.read_csv(historical/'run/frozen_seed/frame_runtime.csv').stamp_ns.to_numpy(dtype=np.int64)
    times=times[times>=START]
    gt=gt[gt[:,0]>=START*1e-9]
    j,i=matching_time_indices(gt[:,0],times*1e-9,max_diff=TOLERANCE)
    df=pd.DataFrame({'stamp_ns':times[i],'ref_ts':gt[j,0],'ref_x':gt[j,1],
                     'ref_y':gt[j,2],'ref_z':gt[j,3]})
    df.to_csv(root/'run/frozen_reference_pairs.csv',index=False,float_format='%.10f')
    d=root/'docs/m4_shield1_continuous'
    pd.DataFrame([{'raw_return_scans_expected':len(times),'reference_return_rows':len(gt),'frozen_pairs':len(df),
       'first_scan_ns':times[0],'last_scan_ns':times[-1],'first_pair_ns':df.stamp_ns.iloc[0],
       'last_pair_ns':df.stamp_ns.iloc[-1],'uncovered_tail_s':(times[-1]-df.stamp_ns.iloc[-1])*1e-9,
       'nearest_neighbor_limit_s':TOLERANCE}]).to_csv(d/'REFERENCE_COVERAGE.csv',index=False)
    raw=np.loadtxt(pub)
    raw=raw[raw[:,0]<OUTBOUND*1e-9]
    b,a=matching_time_indices(raw[:,0],prefix[:,0],max_diff=TOLERANCE)
    x,y=prefix[a,1:4],raw[b,1:4]
    r,t,v=fit(x,y)
    base=(x@r.T+t-y)
    axis=np.linalg.svd(x-x.mean(0),full_matrices=False)[2][0]
    axis*=np.sign(axis@(x[-1]-x[0]))
    ref_axis=r@axis
    ss=[]
    for i,build in enumerate([np.arange(len(x))%3!=0,np.arange(len(x))<len(x)//2,np.arange(len(x))>=len(x)//2]):
        R,T,S=fit(x[build],y[build])
        hold=~build
        e=x[hold]@R.T+T-y[hold]
        diff=((x@R.T+T)-(x@r.T+t))@ref_axis
        ss.append({'split':['interleaved','first_half','second_half'][i],'fit_rows':build.sum(),'hold_rows':hold.sum(),
           'axial_holdout_rmse_m':np.sqrt(np.mean((e@ref_axis)**2)),'full_holdout_rmse_m':np.sqrt(np.mean(np.sum(e*e,axis=1))),
           'axis_projection_difference_max_m':abs(diff).max(),'axis_rotation_angle_deg':np.degrees(np.arccos(np.clip(R@axis@ref_axis,-1,1))),
           'small_sv_over_large':S[-1]/S[0]})
    pd.DataFrame(ss).to_csv(d/'OUTBOUND_ALIGNMENT_SENSITIVITY.csv',index=False,float_format='%.9g')
    print(df.shape,len(gt),r,t,axis, np.sqrt(np.mean(np.sum(base*base,axis=1))),seed)
if __name__=='__main__':
    initial(Path(sys.argv[1]).resolve())
