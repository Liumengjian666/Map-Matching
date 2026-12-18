from pathlib import Path
src=Path('/home/jian/m4_split_ws/run')
out=Path('../../run')
out.mkdir(exist_ok=True)
for name in ['closure_normal.hpp','direction.hpp','trace.hpp','observed_optimizer.hpp','observed_optimizer.cpp','closure_localizer.cpp']:
 s=(src/name).read_text()
 if name=='closure_localizer.cpp':
  s=s.replace('#include "joint.hpp"','#include "r4.hpp"\n#include "pairs.hpp"').replace('"east","west"','"east","west","turn"')
  k='      chosen=fine_points+coarse_points;'
  assert s.count(k)==1
  s=s.replace(k,k+'\n'+Path('apply.inc').read_text())
  s=s[:s.index('      const char mode=std::getenv("SPLIT_MODE")')]+s[s.index('        bievr::LsqRegistration solve(*map,chosen,config);'):].replace('      }\n      stats.converged=joint_ok&&','      stats.converged=')
  assert 'joint_ok' not in s
 (out/name).write_text(s)
(out/'support_probe.hpp').write_bytes((src.parent/'docs/m2_r2_native/support_probe.hpp').read_bytes())
