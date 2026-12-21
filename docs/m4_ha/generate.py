from pathlib import Path
t=Path.home()/'m3_tangent_rt_ws/run'
r=Path('../../run')
m=Path.home()/'m2_native_ws/docs/m2_r2_native/direction.hpp'
q=m.read_text()
(r/'build/qualify.hpp').write_text(q[q.index('namespace m2native'):q.index('inline double angular')]+'}\n')
q=Path('../m4_tproj/project.hpp').read_text()
(r/'build/basis.hpp').write_text(q[:q.index('inline Matrix66 local')]+'}\n')
s=(t/'build/ls.cpp').read_text()
assert s.count('const double r = p_o.z() - I;')==2
s=s.replace('namespace bievr {','#include "allocate.hpp"\nnamespace bievr {',1)
s=s.replace('  Transform x0 = T_W_L_init;', '''  Transform x0 = T_W_L_init;
  if (config_.img_jacobian || !config_.img_residual)throw std::runtime_error("contract");
  alloc81::allocate(map_,points_j_,x0,config_.huber_delta);''')
s=s.replace('const double r = p_o.z() - I;', 'const double r = p_o.z() - (alloc81::use[i] ? I : 0.0);')
assert 'alloc81::allocate' in s
(r/'build/ls.cpp').write_text(s)
f=(t/'fixedbuild/causal.cpp').read_text().replace('"OMIT_TANGENT"','"DIRECTION"')
(r/'fixedbuild/causal.cpp').write_text(f)
