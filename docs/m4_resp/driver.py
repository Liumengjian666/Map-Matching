from pathlib import Path
b=Path('../../run/build')
p=b/'causal.cpp'
s=p.read_text()
r=(Path.home()/'m7_radix_ws/run/build/causal.cpp').read_text()
x=r[r.index('    if(replay){'):r.index('    if(replay){')+2500]
x=x[:x.index('    const auto io=')]
x=x.replace('early85(','correct63(').replace('true,seed85,frame','false')
x=x[:x.index('      frames<<')]+'''      frames<<frame<<','<<ns<<','<<scan->size()<<','<<z.it<<','<<z.hits;pose_csv(frames,ans);frames<<std::endl;
'''+x[x.index('     }\n     dispatch->prefix=true;'):]
s=s.replace('  std::ofstream receipt','  const char* replay=getenv("REPLAY85");std::ifstream prior(replay?replay:"");if(replay)check8();\n  std::ofstream receipt')
s=s.replace('    const auto io=Clock::now();auto raw',x+'    const auto io=Clock::now();auto raw')
assert s.count('pose_csv(frames,ans)')==1
p.write_text(s)
