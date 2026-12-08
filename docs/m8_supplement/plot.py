"""Plot full common-frame trajectories and the matched-runner ablation."""
import csv
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

root = Path(sys.argv[1])
records = list(csv.DictReader((root/'COMPARATIVE_RESULTS.csv').open()))
selected = {r['method']:r for r in records if r['dataset']=='IILABS' and r['scope']=='full'}
fig, axes = plt.subplots(1,2,figsize=(12,5),layout='constrained')
for arm,color in [('A','tab:blue'),('GICP','tab:green'),('M1','tab:orange')]:
    d = np.genfromtxt(root/f'full_{arm}_trajectory.csv',delimiter=',',names=True)
    if arm=='A':
        axes[0].plot(d['ref_x'],d['ref_y'],label='OptiTrack',color='black',lw=2)
    axes[0].plot(d['x'],d['y'],label=arm,color=color,lw=0.9,alpha=.8)
axes[0].set(xlabel='Map x (m)',ylabel='Map y (m)',title='IILABS Slippage • full trajectory')
axes[0].set_aspect('equal')
axes[0].legend()
for name, r in selected.items():
    if name in ('A','GICP'):
        continue
    x,y = float(r['core_median_ms']),float(r['ATE_RMSE_m'])*1000
    axes[1].scatter(x,y,s=max(28,float(r['mean_points'])/160))
    labels = {'M8A':'Full NDT','Random7':'Random 7','Random19':'Random 19','Random31':'Random 31'}
    offsets = {'Random7':(4,8),'Random31':(6,-13),'Random19':(4,7)}
    axes[1].annotate(labels.get(name,name),(x,y),xytext=offsets.get(name,(4,6)),textcoords='offset points')
axes[1].set(xlabel='Core median (ms)',ylabel='ATE RMSE (mm)',title='Same NDT runner • marker size ∝ point count')
axes[1].margins(.25,.24)
axes[1].grid(alpha=.2)
fig.savefig(root/'IILABS_TRAJECTORY_AND_ACCURACY_COST.png',dpi=170)

if any(r['dataset']=='Boreas' for r in records):
    fig, axes = plt.subplots(1,2,figsize=(12,4.8),layout='constrained')
    for arm in ('A','GICP'):
        d = np.genfromtxt(root/f'Boreas_short_{arm}_trajectory.csv',delimiter=',',names=True,dtype=None)
        if arm=='A':
            axes[0].plot(d['ref_x'],d['ref_y'],label='POSPac',color='black',lw=2)
        axes[0].plot(d['x'],d['y'],label=arm,lw=1.3)
        axes[1].plot((d['stamp_ns']-d['stamp_ns'][0])*1e-9,d['APE_m'],label=arm)
    axes[0].set(xlabel='East (m)',ylabel='North (m)',title='Boreas • fixed winter map')
    axes[0].set_aspect('equal')
    axes[1].set(xlabel='Time from first scan (s)',ylabel='Position error (m)',title='Spring query • first 20 s')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend()
    fig.savefig(root/'BOREAS_SHORT_TRAJECTORY.png',dpi=170)
