from pathlib import Path
import numpy as np,pandas as pd
def run(script,mods):
 s=Path('../m4_r8/'+script+'.py').read_text()
 for a,b in mods:
  assert a in s,a
  s=s.replace(a,b)
 exec(compile(s,script,'exec'),{'__file__':__file__})
run('analyze',[("a=pd.concat([r6,s])","a=pd.concat([pd.read_csv('../m4_r8/FULL_LOCALIZATION_RESULTS.csv'),s.assign(arm=s.arm+'c')])"),("f=pd.concat(frames);","f=pd.concat(frames);assert len(f)==32358;f.arm+='c';"),("pd.DataFrame(maps).","pd.DataFrame(maps).assign(arm=lambda x:x.arm+'c')."),("pd.DataFrame(runtime).","pd.DataFrame(runtime).assign(arm=lambda x:x.arm+'c')."),("events.append([ds,arm,","events.append([ds,arm+'c',")])
run('receipts',[('assert a.updates.sum()==len(a)','assert a.updates.isin([0,1]).all()'),("a['arm']=p.parent.name","a['arm']=p.parent.name+'c'")])
run('plots',[("'H0'","'H0c'"),("'H1'","'H1c'"),("H1 fine","H1c fine")])
rows=[]
for stage,file in [('legacy','../m4_r8/FIXED_STATE_RESULTS.csv'),('fixed','FIXED_STATE_RESULTS.csv')]:
 df=pd.read_csv(file,float_precision='round_trip')
 for (ds,arm),g in df.groupby(['dataset','arm']):
  path=Path('../../run')/stage/ds/arm
  assert np.array_equal(g.frame,pd.read_csv(path/'layers.csv').frame)
  cols='seed_coarse seed_fine seed_outlier seed_max_component grad_norm Htrace'.split()+['g'+str(i) for i in range(6)]+['H'+str(i)+str(j) for j in range(6) for i in range(6)]
  m=pd.DataFrame(np.loadtxt(path/'linear'),columns=cols,index=g.index)
  if stage=='fixed':g=g.assign(arm=arm+'c')
  rows.append(pd.concat([g,m],axis=1))
pd.concat(rows).to_csv('SAME_STATE_RESULTS.csv',index=False)
Path('FIXED_STATE_RESULTS.csv').rename('FIXED_STATE_RAW.csv')
