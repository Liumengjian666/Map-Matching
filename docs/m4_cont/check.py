import numpy as np
import pandas as pd
from pathlib import Path
root=Path('../../run')
for k in ['east','west']:
 a,b=np.fromfile(root/(k+'.cells'),'<f8',count=2)
 for h in a,b:
  x,w=np.polynomial.legendre.leggauss(6)
  m=w*15/16*(1-x*x)**2
  assert abs(m.sum()-1)<1e-12 and abs(m@(x*h)**2-h*h/7)<1e-12
  K=lambda d:15/16/h*max(0,1-(d/h)**2)**2
  assert K(h)==K(-h)==0 and K(h-1e-9)/1e-9<.001
 for arm in ['Smooth','Zero']:
  d=root/'fixed'/(k+'_'+arm)
  v=pd.read_csv(d/'selection.csv')
  prev=pd.read_csv(Path.home()/'m4_chart_ws/run/fixed'/(k+'_'+('Plane' if arm=='Zero' else 'Surface'))/'selection.csv')
  assert v[['seen','group0','group1','qualified','replaced']].equals(prev[['seen','group0','group1','qualified','replaced']])
  assert np.array_equal(np.loadtxt(d/'map97')[:3],np.loadtxt(Path.home()/'m4_chart_ws/run/fixed'/(k+'_Surface')/'map97')[:3])
  cross=[int(z.split()[1]) for z in d.with_suffix('.log').read_text().splitlines() if z.startswith('cross98 ')]
  print(k,arm,a,b,v.fd.max(),cross)
  assert sum(cross)>0
