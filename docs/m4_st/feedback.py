import pandas as pd
import numpy as np
from pathlib import Path
x=pd.read_csv('full/east.csv.gz')
y=pd.read_csv(Path.home()/'m3_tangent_rt_ws/run/full/east_Off/frames.csv')
assert np.array_equal(x.stamp,y.stamp)
z=x[['frame','time','state','changed','position_error']].copy()
z['off_error']=pd.read_csv('full/east_Off_errors.csv').position_error
for name,cols in [('prediction','px py pz'),('match','mx my mz'),('posterior','x y z')]:
 z[name+'_gap_m']=np.linalg.norm(x[cols.split()]-y[cols.split()],axis=1)
z.to_csv('EAST_FEEDBACK.csv.gz',index=False)
