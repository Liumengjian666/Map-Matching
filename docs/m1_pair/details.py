import pandas as pd,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
f=pd.read_csv('FIXED.csv')
A=f[f.arm=='A'].set_index('frame')
for j in 'xyz':f['d'+j]=f[j]-f.frame.map(A[j])
f['delta_mm']=1000*np.linalg.norm(f[['dx','dy','dz']],axis=1)
print(f.groupby('arm').delta_mm.agg(['median','max']))
g=pd.read_csv('TRAJECTORIES.csv.gz')
s=g[g.site=='shield']
fig,ax=plt.subplots(1,3,figsize=(14,4),constrained_layout=True)
for name,d in s.groupby('method'):
 mask=d.axis_error_m.notna()
 ax[0].plot(d.frame[mask],d.axis_error_m[mask],label=name)
 ax[1].plot(d.frame,d.effective,label=name,alpha=.7)
 if name!='A':
  a=f[f.arm==name]
  ax[2].plot(a.frame,a.delta_mm,'o-',label=name)
for a,l in zip(ax,['Signed axial error (m)','Effective points','Fixed fit distance to F (mm)']):
 a.grid(alpha=.25);a.set_xlabel('Shield1 frame');a.set_ylabel(l);a.legend(fontsize=7,ncol=2)
fig.savefig('shield.png',dpi=135)
for name,d in s.groupby('method'):
 print(name,[round((x.axis_error_m.pow(2).mean())**.5,4) for x in np.array_split(d,4)],d.axis_error_m.abs().max())
print(g.groupby('site').corrections.agg(['sum','count']))
print(g.query('method.str.startswith("P")').groupby(['site','method']).dense.mean())
