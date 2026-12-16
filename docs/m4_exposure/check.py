import sys,csv,gzip
from pathlib import Path
from bisect import bisect_left
for t in ('east','west'):
    d=Path(sys.argv[1])/(t+'_Geo')
    def read(f,keys):
        return [tuple(int(r[k]) for k in keys) for r in csv.DictReader(f)]
    a=['frame','stamp']
    b=['qualified','selected']
    frames=read(open(d/'frames.csv'),a)
    flags=read(open(d/'selection.csv'),b)
    with gzip.open('../m4_deskew/archive/'+t+'_Geo.csv.gz','rt') as f:
        assert len(frames)==len(flags)
        assert read(f,a+b)==[x+y for x,y in zip(frames,flags)]
    ts=[x[1] for x in frames]
    edges=[bisect_left(ts,ts[0]+((ts[-1]-ts[0])*i+11)//12) for i in range(12)]+[len(ts)]
    results=[r for r in csv.DictReader(open('blocks.csv')) if r['tube']==t]
    assert len(results)==12
    for r,l,h in zip(results,edges,edges[1:]):
        ids=[i for i in range(l,h) if flags[i][0]==1 and flags[i][1]>0 and ts[i]+5*10**9<=ts[-1]]
        assert (str(ids[0]) if ids else '')==r['first_frame']
        assert int(r['eligible'])==len(ids) and h-l==int(r['total'])
    print(t,len(ts),'archive == driver logs; all 12 blocks verified')
