from pathlib import Path
h=Path.home()
b=Path('../../run/build')
a=h/'m3_tangent_rt_ws/run/build'
t=h/'m4_tangent_ws/run'
s=(h/'m2_native_ws/docs/m2_r2_native/direction.hpp').read_text()
(b/'qualify.hpp').write_text(s[s.index('namespace m2native'):s.index('inline double angular')]+'}\n')
s=(a/'ls.cpp').read_text()
s=s.replace('namespace bievr {','''#include "project.hpp"
namespace bievr {
static wp::State st;
bool legacy=false;''',1)
s=s.replace('  Transform x0 = T_W_L_init;', '''  Transform x0 = T_W_L_init;
  if(!legacy)st.init(map_,points_j_,x0,config_.huber_delta,getenv("FIXED")!=nullptr);''')
s=s.replace('  return x0;', '''  if(!legacy){
    static std::ofstream out(getenv("TRACE"));
    static bool header=true;
    if(header){out<<"state,rank,selected,initial,changed,hash,e0,e1,e2,analysis_ms,it,linear_hits,sx,sy,sz,tx,ty,tz\\n"<<std::setprecision(17);header=false;}
    out<<st.label<<','<<std::lround(st.P.trace())<<','<<points_j_.size()<<','<<st.count<<','<<st.changed<<','<<st.hash;
    for(int j=0;j<3;j++)out<<','<<st.spectrum[j];
    out<<','<<st.ms<<','<<outer_iterations<<','<<num_effective_points_;
    for(auto p:{T_W_L_init,x0})for(int i=0;i<3;i++)out<<','<<p.translation()[i];
    out<<'\\n';
  }
  return x0;''')
s=s.replace('  Accumulator identity_accumulator;', '''  Matrix66 L=Matrix66::Zero();
  if(!legacy&&st.active&&compute_jacobians)L=wp::local(st.P,T_W_L.linear());
  Accumulator identity_accumulator;''')
s=s.replace('Row6 J = SE3_Jac.row(2) - (I_Jac * SE3_Jac.topRows<2>());','''Row6 J=SE3_Jac.row(2);
          if(legacy)J-=I_Jac*SE3_Jac.topRows<2>();
          else if(st.active)J-=(I_Jac*SE3_Jac.topRows<2>())*L;''')
assert s.count('else if(st.active)')==1
(b/'ls.cpp').write_text(s)
s=(t/'ablate.cpp').read_text()
s='namespace bievr {extern bool legacy;}\n'+s.replace('      bievr::LsqRegistration solve(*map,chosen,cfg);','''      if(getenv("FIXED")&&(frame_number==0||frame_number==40||frame_number==80||frame_number==119||frame_number==159||frame_number==199)){
        bievr::legacy=false;
        bievr::LsqRegistration test(*map,chosen,cfg);test.computeTransformation(seed);
      }
      bievr::legacy=getenv("FIXED")!=nullptr;
      bievr::LsqRegistration solve(*map,chosen,cfg);''')
(b/'ablate.cpp').write_text(s)
s=(t/'compile.sh').read_text().replace('run/ablate.cpp','run/build/ablate.cpp run/build/ls.o')
Path('../../run/shield.sh').write_text(s)
s=(a.parent/'fixedbuild/causal.cpp').read_text().replace('off<2','off<1')
Path('../../run/fixedbuild/causal.cpp').write_text(s)
import pandas as pd
frames=pd.read_csv('../m4_tproj/full/east.csv.gz')
ids=frames.loc[frames.state=='DEGENERATE_MULTI','frame'].tolist()
assert len(ids)==8
s=s.replace('if(frame==0||frame==stop/2||frame==stop-1)', 'if(getenv("CHECK_MULTI")?('+'||'.join('frame=='+str(j) for j in ids)+'):(frame==0||frame==stop/2||frame==stop-1))').replace('off<1;off++','off<(getenv("CHECK_MULTI")?2:1);off++')
Path('../../run/fixedbuild/causal.cpp').write_text(s)
p=b/'ls.cpp'
p.write_text(p.read_text().replace('else if(st.active)J-=', 'else if(st.active&&!omit)J-=').replace('bool legacy=false;', 'bool legacy=false,omit=false;').replace('if(!legacy)st.init','omit=getenv("CHECK_MULTI")&&getenv("OMIT_TANGENT");if(!legacy)st.init'))
