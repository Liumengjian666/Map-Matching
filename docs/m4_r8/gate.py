import csv,re
from pathlib import Path
p=Path('../../run')
for mode in ('fixed','smoke'):
 for ds in (['FusionPortable','east','Boreas','west','turn'] if mode=='fixed' else ['FusionPortable','east','Boreas']):
  for arm in ['H0','H1']:
   d=p/mode/ds/arm
   r=list(csv.DictReader(open(d/'layers.csv')))
   assert len(r)==(10 if mode=='smoke' else (4 if ds=='Boreas' else 2))
   assert all(float(a['end'])<=float(a['initial']) and int(a['hits'])>=250 and int(a['updates'])==int(mode=='smoke') for a in r)
   assert (sum(int(a['fine']) for a in r)>0)==(arm=='H1')
   if mode=='fixed':assert float(re.search('finite_diff (\\S+)',d.with_suffix('.log').read_text())[1])<1e-4
   print(mode,ds,arm,len(r))
(p/'qualified').touch()
