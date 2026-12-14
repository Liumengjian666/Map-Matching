from pathlib import Path
import numpy as np,pandas as pd,json,gzip
out=Path('docs/m4_split')
src=Path('run/gate')
a=pd.read_csv('docs/m3_rep/TRAJECTORIES.csv.gz',float_precision='round_trip').query("site=='shield' and method=='A'").reset_index(drop=True)
b=pd.read_csv(src/'F.csv',float_precision='round_trip')
q=pd.read_csv(src/'shield.directions.csv')
assert len(q)==len(a)==len(b)==200
for k in 'frame stamp_ns x y z qx qy qz qw corrections selected_xyz_hash selected_fine selected_coarse effective'.split():
 assert (a[k]==b[k]).all(), k
assert (q.input==b.selected_fine).all() and (q.frame==b.frame).all() and (q.stamp==b.stamp_ns).all()
assert (q.first_effective<=q.input).all() and (q['last_effective']<=q.input).all()
assert (b.corrections.iloc[:20]==1).all()
ok=q.first_state=='DEGENERATE_SINGLE'
pair=q.valid_pair==1
assert (pair==(ok & (q.proposal==1))).all()
assert (q.source_frame[q.proposal==1]==q.frame[q.proposal==1]-1).all()
stat=dict(frames=len(q),single=int(ok.sum()),offers=int(q.proposal.sum()),pairs=int(pair.sum()),within20=int((q.angle_deg<=20).sum()),false=int(q.false_proxy.sum()),invalid=int((~ok).sum()),updates=int(b.corrections.sum()))
passed=stat['single']>=100 and stat['offers']>=100 and stat['pairs']>=20 and stat['within20']>=.9*stat['pairs'] and stat['false']<=.05*stat['invalid']
stat['direction_pass']=bool(passed)
print(stat)
print(q.first_state.value_counts(),q.last_state.value_counts())
print(q[['input','first_effective','first_S_eig0','first_S_eig2','angle_deg']].describe())
q.to_csv(out/'DIRECTION.csv',index=False)
b.to_csv(out/'F.csv.gz',index=False)
q.iloc[[0,40,80,119,159,199]].to_csv(out/'SIX.csv',index=False)
(out/'gate.json').write_text(json.dumps(stat,indent=2)+'\n')
