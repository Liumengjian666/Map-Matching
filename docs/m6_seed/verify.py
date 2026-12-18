import sys,csv,math
from pathlib import Path
run=Path('../../run')
p=Path(sys.argv[1]);base=Path.home()/'m4_corridor_ws/run'
arm,s=p.name.split('_')
ref=base/('H0c_'+s) if abs(float(s))!=.9 else run/('H0c_'+s)
assert (p/'states').read_bytes()==(ref/'states').read_bytes()
assert float((p/'receipt').read_text().split()[-1])==0
def rows(folder,name='frames'):
 with (folder/(name+'.csv')).open() as f:return list(csv.DictReader(f))
a=rows(p);b=rows(ref);assert len(a)==len(b)==607
z=rows(p,'seed') if arm.startswith('G') else None
if z:assert len(z)==607
for i,(x,y) in enumerate(zip(a,b)):
 assert all(x[k]==y[k] for k in ['frame','stamp','imu','points','window'])
 assert int(x['iter'])<=35 and int(x['valid'])==int(int(x['hits'])>=250)
 if not i or x['window']!=a[i-1]['window']:
  assert all(x[k]==y[k] for k in ['px','py','pz'])
 if z:
  t=z[i]
  for k in 'xyz':
   assert abs(float(t['t'+k])-float(x['p'+k])-float(t.get('d'+k,0)))<1e-5
  if int(t['guided']):assert int(t['common'])>=250 and float(t['peak_score'])>float(t['center_score'])
for line in (p/'states').read_text().splitlines():
 v=list(map(float,line.split()))
 assert abs(math.dist(v[5:8],v[-3:])-abs(float(s)))<1e-5
print(p,'verified')
