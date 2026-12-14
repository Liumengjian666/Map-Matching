from pathlib import Path
import numpy as np,pandas as pd,matplotlib.pyplot as plt,hashlib,json
home=Path.home()
mp=home/'p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd'
data=home/'m8_full_ws/run/fp_complete'
hist=home/'m4_r9_ws/run/full/FusionPortable/H0/trajectory.csv'
with mp.open('rb') as f:
 for i in range(9):line=f.readline()
 assert line.strip()==b'DATA binary'
 xy=np.fromfile(f,'<f4').reshape(-1,4)[:,:2].astype(float)
def inside(a):return (a[:,0]>=10)&(a[:,0]<=90)&(a[:,1]>=-3)&(a[:,1]<=2)
m=xy[inside(xy)]
def axis(x):
 v,U=np.linalg.eigh(np.cov(x.T));assert v[1]>=20*v[0]
 return U[:,1]*np.sign(U[0,1]),v[1]/v[0]
d,ratio=axis(m)
angle=np.degrees(np.arccos(axis(m[m[:,0]<50])[0]@axis(m[m[:,0]>=50])[0]))
assert angle<=5
h=pd.read_csv(hist,float_precision='round_trip')
t=h.stamp_ns.to_numpy()
assert len(t)==5726 and np.array_equal(t,pd.read_csv(data/'scans.tsv',sep=r'\s+',header=None)[0])
fig,ax=plt.subplots(figsize=(11,3.6))
ax.scatter(*xy.T,s=.004,c='0.7');ax.scatter(*m.T,s=.01,c='#24748c')
ax.arrow(*m.mean(0),*(d*15),color='k',width=.15,head_width=1)
rows=[]
for k in range(12):
 i=abs(t-t[0]-(15+5.5*k)*1e9).argmin()
 j=t.searchsorted(t[i]+5000000000)
 a=h[['pred03','pred13']].values[i:j]
 assert inside(a).all() and (not rows or i>=rows[-1][2]),(k,a.min(0),a.max(0))
 rows.append([k,i,j,t[i],j-i,*d])
 ax.plot(*a.T,lw=2);ax.text(*a[0],str(k+1),va='top',fontsize=8)
ax.axis('equal');ax.set_title('Leica XY (m) | frozen corridor and twelve common H0c prediction windows')
fig.tight_layout();fig.savefig('map.png',dpi=140)
pd.DataFrame(rows,columns='window start stop stamp count dx dy'.split()).to_csv('WINDOWS.csv',index=False)
fields=[k+str(i)+str(j) for k in ['pred','ndt','state'] for i in range(4) for j in range(4)]
h.iloc[:rows[-1][2]][['stamp_ns','updates','source']+fields].to_csv('../../run/prefix',sep=' ',index=False,header=False,float_format='%.17g')
rec=dict(axis=d.tolist(),ratio=ratio,angle=angle,points=len(m),scans=int(sum(r[4] for r in rows)),sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [mp,hist,data/'anchor.tsv',data/'imu.tsv',data/'scans.tsv']})
Path('inputs.json').write_text(json.dumps(rec,indent=2)+'\n')
print(rec)
