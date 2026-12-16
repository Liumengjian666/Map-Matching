from pathlib import Path
import csv,requests,hashlib
old=Path.home()/'m4_rt_ws/run'
r=Path('../../run')
rows=[]
for k in ['14-38','14-34','14-28','14-44']:
 d=r/k;d.mkdir(exist_ok=True)
 for p in (old/k).iterdir():
  if p.suffix in ['.csv','.txt','.pdf','.tsv','.bin'] and not (d/p.name).exists():(d/p.name).symlink_to(p)
 step=10 if k in ['14-38','14-34'] else 1
 for row in list(csv.reader(open(d/'objects.tsv'),delimiter='\t'))[::step]:
  rows.append([k]+row)
with open(r/'objects.tsv','w') as f: csv.writer(f,delimiter='\t').writerows(rows)
missing=[int(x[3]) for x in rows if not (r/x[0]/(x[1]+'.bin')).exists()]
print(len(rows),len(missing),sum(missing))
for k in ['14-28','14-44']:
 p=r/k/'dmu_imu.csv'
 if p.exists():continue
 x=requests.get('https://boreas.s3.amazonaws.com/boreas-2024-12-04-'+k+'/imu/dmu_imu.csv',timeout=60)
 x.raise_for_status()
 assert hashlib.md5(x.content).hexdigest()==x.headers['ETag'].strip('"')
 p.write_bytes(x.content)
 print(k,len(x.content))
