"""Plot actual complete trajectories on the independently frozen map."""
import argparse
import csv
import gzip
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

from evaluate import read_reference

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('dataset',choices=['Boreas','FusionPortable'])
for name in ('map','reference','metrics','output'):
    p.add_argument(name,type=Path)
a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
with a.map.open('rb') as f:
    while f.readline().strip()!=b'DATA binary':
        if f.tell()>4096:
            raise ValueError('expected frozen binary XYZI PCD')
    xyz=np.fromfile(f,dtype='<f4').reshape(-1,4)
stamp,r,_=read_reference(a.reference,a.dataset)
fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
sample=xyz[::max(len(xyz)//120000,1)]
axes[0].scatter(sample[:,0],sample[:,1],s=.5,color='#b7bdc6',label='Frozen map',rasterized=True)
axes[0].plot(r[:,0],r[:,1],c='black',lw=.9,label='Published reference')
margin=10.0
xlim=(float(r[:,0].min()-margin),float(r[:,0].max()+margin))
ylim=(float(r[:,1].min()-margin),float(r[:,1].max()+margin))
measured = False
for name,col in (('A','#1484ac'),('GICP','#da5b35')):
    path=a.metrics/(a.dataset+'_'+name+'_trajectory.csv.gz')
    if not path.exists():
        continue
    measured = True
    with gzip.open(path,'rt') as f:
        trace=np.genfromtxt(f,delimiter=',',names=True,dtype=None,encoding='utf-8')
    xy=np.column_stack((trace['x_m'],trace['y_m']))
    inside=(xy[:,0]>=xlim[0])&(xy[:,0]<=xlim[1])&(xy[:,1]>=ylim[0])&(xy[:,1]<=ylim[1])
    xy[~inside]=np.nan
    label=name+' • map footprint' if name=='GICP' else name
    axes[0].plot(xy[:,0],xy[:,1],label=label,c=col,lw=1)
    t=(trace['stamp_ns']-trace['stamp_ns'][0])*1e-9
    axes[1].plot(t,trace['APE_m'],label=name,c=col,lw=1)
axes[0].set(xlim=xlim,ylim=ylim,xlabel='Map x (m)',ylabel='Map y (m)',title=f'{a.dataset} • trajectories within reference extent')
axes[0].set_aspect('equal')
if measured:
    axes[1].set_yscale('log')
    axes[1].set(xlabel='Seconds from initial scan',ylabel='Position error (m, log scale)',title='Full route • strict reference associations')
    axes[1].axhline(.5,linestyle='--',c='gray',lw=.9)
    if a.dataset=='FusionPortable':
        axes[1].axvline(116.598,linestyle=':',c='#da5b35',lw=.9)
        axes[1].annotate('GICP >10 m',xy=(116.598,.5),xytext=(125,1.2),arrowprops={'arrowstyle':'->','color':'#da5b35'},color='#da5b35')
else:
    nearest=cKDTree(xyz[:,:3]).query(r)[0]
    axes[1].plot((stamp-stamp[0])*1e-9,nearest,c='#555d68')
    axes[1].set(xlabel='Seconds from first published pose',ylabel='Nearest map point distance (m)',
                title='Reference centres to map • geometric proxy')
for ax in axes:
    ax.grid(alpha=.22)
    if ax.get_legend_handles_labels()[0]:
        ax.legend()
fig.savefig(a.output/(a.dataset+'_MAP_COVERAGE.png'),dpi=170)
table=a.metrics/(a.dataset+'_RESULTS.csv')
if table.exists():
    with table.open() as f:
        rows=list(csv.DictReader(f))
    fig,ax=plt.subplots(figsize=(7,4.5),layout='constrained')
    for row in rows:
        x,y=float(row['core_median_ms']),float(row['ATE_RMSE_m'])
        ax.scatter(x,y,s=65)
        offset=(-36,5) if row['method']=='GICP' else (5,5)
        ax.annotate(row['method'],(x,y),xytext=offset,textcoords='offset points')
    ax.set_yscale('log')
    ax.margins(x=.12,y=.2)
    ax.set(xlabel='Core latency median (ms)',ylabel='ATE RMSE (m, log scale)',title=f'{a.dataset} • full-run accuracy and computation')
    ax.grid(alpha=.22)
    fig.savefig(a.output/(a.dataset+'_ACCURACY_RUNTIME.png'),dpi=170)
