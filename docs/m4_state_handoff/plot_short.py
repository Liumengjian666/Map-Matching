#!/usr/bin/env python3
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd

root=Path(sys.argv[1])
trace=pd.read_csv(root/'INITIALIZATION_CAUSAL_TRACE.csv')
fig,ax=plt.subplots(3,1,sharex=True,figsize=(11,8),layout='constrained')
for name,arm in trace.groupby('arm'):
    t=arm.time_from_fork_s
    r=arm.ax_m.notna()
    ax[0].plot(t[r],arm.ax_m[r],'.-',label=name)
    for k,style in [('pred_ax_m','--'),('match_ax_m',':')]:
        if name=='W0':
            continue
        ax[0].plot(t[r],arm[k][r],style,alpha=.45,label=f'{name} {k[:-5]}')
    ax[1].plot(t,arm.vx,label=name)
    ax[2].plot(t,arm.effective,label=name)
for axis in ax:
    axis.axvline(0,color='k',ls=':',lw=1)
    axis.legend(ncol=4,loc='best')
ax[0].set(ylabel='Conditional axial error (m)',yscale='symlog')
ax[1].set(ylabel='Map-frame X velocity (m/s)')
ax[2].set(ylabel='Effective height matches',xlabel='Time since fork (s)')
fig.savefig(root/'CAUSAL_STATE_HANDOFF.png',dpi=140)
