from pathlib import Path
t=Path.home()/'m3_tangent_rt_ws/run'
r=Path('../../run')
s=(t/'build/ls.cpp').read_text()
assert s.count('const double r = p_o.z() - I;')==2
s=s.replace('const double r = p_o.z() - I;', 'const double r = p_o.z() - (plane ? 0.0 : I);')
s=s.replace('namespace bievr {','''#include <fstream>
#include <iomanip>
namespace bievr {
struct Entry{size_t key=0;double x=0,y=0,h=0,r=0,err=0;bool ok=false;};
static std::vector<Entry> ref;''',1)
s=s.replace('  Accumulator identity_accumulator;', '''  const bool plane=getenv("PLANE")!=nullptr;
  const bool audit=compute_jacobians && outer_iterations==1 && getenv("AUDIT_HEIGHT");
  if (config_.img_jacobian || !config_.img_residual)throw std::runtime_error("contract");
  std::vector<Entry> a(audit?points_j_.size():0);
  Accumulator identity_accumulator;''')
s=s.replace('          local_acc.add(r, &J);','''          if(audit){
            double err=0,h=0;
            if(!getSubPixelValue(voxel,x,y,h)||std::abs(h-I)>1e-10)throw std::runtime_error("mask");
            for(int j=0;j<6;++j){
              auto z=[&](double v){
                Point p=points_j_[i];
                if(j<3)p=Eigen::AngleAxisd(v,Point::Unit(j))*p;else p[j-3]+=v;
                return (T_C_W*(T_W_L*p)).z();
              };
              err=std::max(err,std::abs((z(1e-6)-z(-1e-6))/2e-6-J[j]));
            }
            a[i]={hash,x,y,I,r,err,true};
          }
          local_acc.add(r, &J);''')
s=s.replace('  return total.error_sum;', '''  if(audit){
    if(!plane)ref=a;
    else{
      if(a.size()!=ref.size())throw std::runtime_error("pool");
      double fd=0,err=0,h2=0;size_t n=0;
      for(size_t j=0;j<a.size();++j){
        auto& u=a[j];auto& v=ref[j];
        if(u.ok!=v.ok||u.key!=v.key||u.x!=v.x||u.y!=v.y||u.h!=v.h)throw std::runtime_error("identity");
        if(!u.ok)continue;
        ++n;h2+=u.h*u.h;fd=std::max({fd,u.err,v.err});
        err=std::max(err,std::abs(u.r-v.r-u.h));
      }
      if(!n||n!=total.count||fd>1e-6||err>1e-10)throw std::runtime_error("math");
      std::ofstream(getenv("AUDIT_HEIGHT"),std::ios::app)<<std::setprecision(17)<<a.size()<<','<<n<<','<<sqrt(h2/n)<<','<<fd<<','<<err<<std::endl;
    }
  }
  return total.error_sum;''')
assert 'identity"' in s and 'a[i]=' in s
(r/'build/ls.cpp').write_text(s)
f=(t/'fixedbuild/causal.cpp').read_text().replace('"OMIT_TANGENT"','"PLANE"')
(r/'fixedbuild/causal.cpp').write_text(f)
