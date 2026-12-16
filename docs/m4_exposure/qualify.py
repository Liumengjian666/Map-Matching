import csv,gzip,hashlib,json
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
out=[]
results={}
fig,axs=plt.subplots(2,1,figsize=(10,4.5),layout='constrained')
for ax,(tube,n) in zip(axs,[('east',2390),('west',1770)]):
    path=Path('../m4_deskew/archive')/(tube+'_Geo.csv.gz')
    with gzip.open(path,'rt') as f:
        rows=[tuple(int(r[k]) for k in ('frame','stamp','qualified','selected')) for r in csv.DictReader(f)]
    assert len(rows)==n and all(i==r[0] and r[2] in (0,1) and r[3]>=0 for i,r in enumerate(rows))
    assert all(a[1]<b[1] for a,b in zip(rows,rows[1:]))
    start,end=rows[0][1],rows[-1][1]
    span=end-start
    blocks=[[] for _ in range(12)]
    for r in rows:
        blocks[min(11,(r[1]-start)*12//span)].append(r)
    picks=[]
    for b,group in enumerate(blocks):
        q=[r for r in group if r[2]]
        s=[r for r in q if r[3]]
        ok=[r for r in s if end-r[1]>=5000000000]
        if ok: picks.append(ok[0])
        out.append(dict(tube=tube,block=b+1,start_s=b*span/12e9,end_s=(b+1)*span/12e9,total=len(group),qualified=len(q),nonempty=len(s),eligible=len(ok),first_frame=ok[0][0] if ok else '',stamp_ns=ok[0][1] if ok else ''))
        ax.axvspan(b*span/12e9,(b+1)*span/12e9,color='#dbf3eb' if ok else '#f2f4f8',ec='white')
    for j,(label,rs) in enumerate([('First',picks),('Eligible',[r for r in rows if r[2] and r[3] and end-r[1]>=5000000000]),('Qualified',[r for r in rows if r[2]])]):
        ax.scatter([(r[1]-start)/1e9 for r in rs],[j]*len(rs),s=45,marker='o' if j==0 else '|',color=['#ab4512','#06725b','#24528c'][j])
    ax.set(yticks=[0,1,2],yticklabels=['First','Eligible','Qualified'],ylim=(-.6,2.6),xlim=(0,span/1e9),xticks=[b*span/12e9 for b in range(13)],title=f'{tube.title()}  |  {len(picks)} / 12 blocks   (minimum 8)')
    ax.xaxis.set_major_formatter(mpl.ticker.FormatStrFormatter('%.1f'))
    results[tube]=dict(scans=n,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),blocks=len(picks),status='ELIGIBLE' if len(picks)>=8 else 'BLOCKED',**{k:sum(r[k] for r in out if r['tube']==tube) for k in ['qualified','nonempty','eligible']})
axs[-1].set_xlabel('Elapsed time (s)')
fig.savefig('exposure.png',dpi=150)
with open('blocks.csv','w') as f:
    w=csv.DictWriter(f,fieldnames=out[0]);w.writeheader();w.writerows(out)
Path('results.json').write_text(json.dumps(results,indent=2)+'\n')
