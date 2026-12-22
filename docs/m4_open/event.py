import numpy as np,pandas as pd
import matplotlib.pyplot as plt
f=pd.read_csv('archive/west_Gate.csv.gz');b=pd.read_csv('archive/west_H1c.csv.gz')
x=f.elapsed_s.between(88.666,110.286)
j=f.qualified.ne(f.qualified.shift()).cumsum()
s=f[j==j[x.idxmax()]].copy()
assert x.sum()==209 and f.qualified[x].all() and j[x].nunique()==1
fig,ax=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
for c,label in [('p','prediction'),('m','match'),('','posterior')]:
 cols=[c+i for i in 'xyz']
 a=np.linalg.norm(f[cols].values-b[cols].values,axis=1)
 s[label]=a[s.index]
 ax[0].plot(s.elapsed_s,s[label],label=label)
 print(label,s[label].iloc[0],s[label].max())
for tag in ['H0c','H1c','Gate']:
 y=pd.read_csv('archive/west_'+tag+'.csv.gz')
 s[tag]=y.along_m
 ax[1].plot(s.elapsed_s,s[tag],label=tag)
for a in ax:
 a.legend();a.axvspan(88.666,110.286,alpha=.12,color='red');a.grid(alpha=.3)
ax[0].set_ylabel('Gate vs H1c (m)');ax[1].set_ylabel('Signed axial error (m)');ax[1].set_xlabel('Time (s)')
fig.savefig('west.png',dpi=125)
s[['frame','elapsed_s','qualified','fine','prediction','match','posterior','H0c','H1c','Gate']].to_csv('WEST_SHARED_TABLE.csv',index=False)
