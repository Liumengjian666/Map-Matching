from pathlib import Path
b=Path('../../run/build')
s=(b/'causal.cpp').read_text()
a=s[s.index('Cloud::Ptr correct63'):s.index(' Cloud::Ptr scan(new Cloud);scan->reserve(n);',s.index('Cloud::Ptr correct63'))]
a=a.replace('correct63','early85').replace('bool test){','bool test,unsigned seed,unsigned frame){').replace(' std::vector<PointTime63> times(n);',' static std::vector<PointTime63> times;times.resize(n);').replace(' std::vector<Bin63> bins;',' static std::vector<Bin63> bins;bins.clear();')
i=s.index('struct Dispatch')
s=s[:i]+a+Path('early.inc').read_text()+s[i:]
s=s.replace('delta_mean,delta_max,front_ms','compensated,source,id_hash,pick_ms,front_ms')
s=s.replace('  std::ofstream receipt','  unsigned seed85=std::stoul(getenv("POINT_SEED"));const char* replay=getenv("REPLAY85");std::ifstream prior(replay?replay:"");\n  std::ofstream receipt')
s=s.replace('auto scan=correct63(raw','auto scan=early85(raw').replace('ns,last,stop==20);','ns,last,stop==20,seed85,frame);')
i=s.index('    const auto io=Clock::now();auto raw=load')
s=s[:i]+Path('fixed.inc').read_text()+s[i:]
(b/'causal.cpp').write_text(s)
