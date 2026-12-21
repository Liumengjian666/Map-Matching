"""Descriptive paired series, not a gate or an independent sample test."""
import pandas as pd,numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
rows=[]
fig,axes=plt.subplots(2,2,figsize=(13,6.3),layout='constrained')
for j,k in enumerate(['east','west']):
 p=pd.read_csv('archive/'+k+'_Plane.csv.gz')
 h=pd.read_csv('../m3_tangent_rt/archive/'+k+'_Off.csv.gz')
 assert np.array_equal(p.stamp,h.stamp)
 t=p.elapsed_s
 for f,c,n in [(p,'#225b92','Plane'),(h,'#cb5026','Off (height)')]:
  axes[0,j].plot(t,f.along_m*1000,label=n,lw=.9,color=c)
 axes[0,j].legend()
 axes[0,j].set_title(k+' / signed axial error (mm)')
 gain=(p.along_m**2-h.along_m**2)
 axes[1,j].plot(t,gain.cumsum(),color='#12614f')
 axes[1,j].set_title('Cumulative squared axial error saved (m²)')
 axes[1,j].set_xlabel('Elapsed (s)')
 for a in axes[:,j]:a.grid(alpha=.25);a.axhline(0,color='k',lw=.55)
 for i,ix in enumerate(np.array_split(np.arange(len(t)),4)):
  rows.append(dict(scene=k,quarter=i+1,n=len(ix),start=t.iloc[ix[0]],end=t.iloc[ix[-1]],plane=np.sqrt((p.along_m.iloc[ix]**2).mean()),height=np.sqrt((h.along_m.iloc[ix]**2).mean()),saved=gain.iloc[ix].sum()))
fig.savefig('paired.png',dpi=135)
pd.DataFrame(rows).to_csv('DESCRIPTIVE_BLOCKS.csv',index=False)
