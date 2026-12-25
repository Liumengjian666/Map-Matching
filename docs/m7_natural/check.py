import hashlib,json,csv
from pathlib import Path
for k,n in [('east',2390),('west',1770)]:
 d=Path.home()/'m4_deskew_ws/run'/k
 sha=lambda x:hashlib.sha256(x.read_bytes()).hexdigest()
 m=json.loads((d.joinpath("map.pcd").resolve().parent/"map_receipt.json").read_text())
 assert m['sha256']==sha(d/'map.pcd')
 a=list(csv.DictReader(open(d/'identity.csv')))
 scans=(d/'scans.tsv').read_text().splitlines()
 assert n==len(a)==len(scans)
 for r,line in zip(a,scans):
  t,f=line.split()
  assert t==r['stamp'] and (d/f).stat().st_size>16*int(r['n']) and sha(d/(f+'.time'))==r['sha256']
 print(k,n,m['sha256'],sha(d/'identity.csv'),sha(d/'imu.tsv'),sha(d/'gyro'),sha(d/'anchor.tsv'))
