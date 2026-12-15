import sys,csv,requests,hashlib,time,concurrent.futures
from pathlib import Path
sys.path.insert(0,'/home/jian/m8_full_ws/docs/m8_full')
from fetch import BASE,list_objects
root=Path('../../run')
def inventory(t):
 seq='boreas-2024-12-04-'+t
 d=root/t;d.mkdir(exist_ok=True)
 for f in ['applanix/lidar_poses.csv','calib/T_applanix_lidar.txt','calib/T_applanix_dmu.txt','applanix/gt_errors.pdf']+(['imu/dmu_imu.csv'] if t in ['14-38','14-34'] else []):
  p=d/Path(f).name
  if p.exists():continue
  for retry in range(3):
   try:
    r=requests.get(BASE+'/'+seq+'/'+f,timeout=30);r.raise_for_status()
    if '-' not in r.headers['ETag']:assert hashlib.md5(r.content).hexdigest()==r.headers['ETag'].strip('"')
    p.write_bytes(r.content);break
   except Exception as e:
    print(t,f,e,flush=True)
    if retry==2 and not f.endswith('pdf'):raise
 if (d/"objects.tsv").exists():return
 for attempt in range(5):
  try:objs=sorted(list_objects(seq));break
  except requests.RequestException:
   if attempt==4:raise
 tt=[int(l[0]) for l in list(csv.reader(open(d/'lidar_poses.csv')))[1:]]
 print(t,len(objs),len(tt),tt[:1],tt[-1:],flush=True)
 assert [v[0] for v in objs]==tt
 with (d/'objects.tsv').open('w') as out:csv.writer(out,delimiter='\t').writerows(objs)
if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(4) as ex:list(ex.map(inventory,['14-28','14-38','14-44','14-34']))
