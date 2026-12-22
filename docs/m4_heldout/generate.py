from pathlib import Path
b=Path('../../run/build')
p=b/'causal.cpp'
s=p.read_text()
s=s.replace('Cloud::Ptr early85','std::vector<float> probes87; double probe_ms87; unsigned long long probe_hash87;\nCloud::Ptr early85')
s=s.replace(' const auto finished=Clock::now();',Path('probe.inc').read_text()+' const auto finished=Clock::now();')
s=s.replace('<<z.hits<<std::endl;',"<<z.hits<<','<<z.fine;pose_csv(frames,p0);pose_csv(frames,ans);frames<<std::endl;")
s=s.replace('if(arm=="H0c"&&sign==0)','if(sign==0)')
assert s.count('disjoint probes')==s.count('pose_csv(frames,ans)')==1
p.write_text(s)
p=b/'kernel.cpp'
s=p.read_text()
i=s.index(' if(ok){',s.index('Receipt align8('))
s=s[:i]+Path('choose.inc').read_text()+s[s.index(' std::sort(pool.begin()',i):]
s=s.replace('Receipt align8(',Path('contrast.inc').read_text()+'Receipt align8(')
s=s.replace('projected,anchors,selected,different,selection_ms','common,singletons,selected,different,probe_ms,probe_n,probe_hash,chosen_hash,shuffle_hash,selection_ms')
s=s.replace("<<(pool!=use)<<','","<<(pool!=use)<<','<<probe_ms87<<','<<probes87.size()/3<<','<<probe_hash87<<','<<digest(use)<<','<<digest(pool)<<','")
p.write_text(s)
