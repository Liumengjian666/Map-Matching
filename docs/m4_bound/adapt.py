from pathlib import Path
src=Path('/home/jian/m4_split_ws/run')
out=Path('../../run')
out.mkdir(exist_ok=True)
for name in ['closure_normal.hpp','direction.hpp','trace.hpp','observed_optimizer.hpp','observed_optimizer.cpp','closure_localizer.cpp']:
 s=(src/name).read_text()
 if name=='observed_optimizer.hpp':
  s=s.replace('namespace bievr {','namespace bievr { struct Keep;').replace('size_t dense_size','Keep* keep=nullptr; size_t dense_size')
 if name=='observed_optimizer.cpp':
  s=s.replace('#include "observed_optimizer.hpp"','#include "keep.hpp"')
  assert s.count('size_t hash = map_.hashIndex(p_W);')==2
  s=s.replace('size_t hash = map_.hashIndex(p_W);','''if(keep && keep->ready && keep->rows[i].active){
            auto& row=keep->rows[i];
            const auto& h=row.h;
            double& value=compute_jacobians?row.current:row.trial;
            if(!h.covers(p_W)){
              value=-1;
              local_acc.error_sum+=cap;
              continue;
            }
            const double residual=h.n.dot(p_W-h.mu);
            value=.5*residual*residual;
            Row6 j;
            if(compute_jacobians){
              j.tail<3>()=h.n.transpose()*T_W_L.linear();
              j.head<3>()=-j.tail<3>()*skew_points_j_[i];
            }
            local_acc.add(residual,compute_jacobians?&j:nullptr);
            continue;
          }
          size_t hash = map_.hashIndex(p_W);''')
  s=s.replace('if(i>=dense_size)continue;','''if(i>=dense_size){
            if(keep&&!keep->ready){
              auto& c=keep->rows[i];
              c.fine=true;c.w=p_W;c.residual=r;
              c.g=T_W_L.linear()*J.tail<3>().transpose();
              c.normal=T_C_W.linear().row(2).transpose();
            }
            continue;
          }''')
  s=s.replace('auto& entry=trace->iterations[trace->size-1];','''if(keep&&!keep->ready){
    keep->choose(trace->iterations[0],dense_size);
    if(!keep->chosen.empty()){trace->size=0;y0=linearize(x0,&H,&b);}
  }
  auto& entry=trace->iterations[trace->size-1];''')
  s=s.replace('  return x0;', '''  if(keep&&!keep->chosen.empty())keep->finish(linearize(x0));
  return x0;''')
  s=s.replace('double rho = (y0 - yi) / (d.dot(lm_lambda_ * d - b));','''const double pred=d.dot(lm_lambda_ * d - b);
    const bool blocked=keep&&!keep->chosen.empty()&&!keep->allow(y0,yi,pred);
    double rho=blocked?-1.:(y0-yi)/pred;''')
  assert 'keep->finish' in s and 'keep->allow' in s
 if name=='closure_localizer.cpp':
  s=s.replace('#include "joint.hpp"','#include "r4.hpp"\n#include "keep.hpp"\n#include "bievr_lio/utils.h"').replace('"east","west"','"east","west","turn"')
  s=s[:s.index('      bool joint_ok=true;')]+Path('inject.inc').read_text()+s[s.index('      stats.converged=joint_ok'):].replace('joint_ok&&','')
 (out/name).write_text(s)
(out/'support_probe.hpp').write_bytes((src.parent/'docs/m2_r2_native/support_probe.hpp').read_bytes())
