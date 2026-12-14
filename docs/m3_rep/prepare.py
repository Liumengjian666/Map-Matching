from pathlib import Path
import subprocess
out=Path('run')
src=Path('docs/m3_rep')
def edit(s,a,b):
 assert s.count(a)==1,a
 return s.replace(a,b)
s=subprocess.check_output(['git','-C','/home/jian/m4_surface_ws/run/BIEVR','show','ccb78282786c3e191e7bb8a8069f751b42ef759e:BIEVR/src/preprocess.cpp'],text=True)
s=s[:s.index('void voxelDownsample')]+(src/'choose.inc').read_text()+s[s.index('void sampleInformed'):]
s=edit(s,'void sampleInformed(', 'void chooseRep(')
s=edit(s,'size_t n_samples) {','size_t n_samples, const Point& direction,size_t frame,char mode) {')
i=s.rindex('}  // namespace bievr')
j=s.rindex('}',0,i)
s=s[:j]+'  replaceOrdinary(map,T_W_L,points_raw,points_coarse,voxel_entries,voxel_scores,n_informed,direction,frame,mode);\n'+s[j:]
(out/'choose.hpp').write_text('#include <random>\n'+s)
p=out/'closure_localizer.cpp'
s=edit(p.read_text(),'#include "support_probe.hpp"','#include "support_probe.hpp"\n#include "choose.hpp"')
s=edit(s,'      bievr::sampleInformed(*map,seed,high,coarse_points,fine_points,.1,300);',r'''      const char mode=std::getenv("REP_MODE")?*std::getenv("REP_MODE"):'A';
      if(live_trace&&live_trace->frame.offer&&(mode=='B'||mode=='C')){
        bievr::chooseRep(*map,seed,high,coarse_points,fine_points,.1,300,live_trace->frame.proposed,frame_number,mode);
      }else bievr::sampleInformed(*map,seed,high,coarse_points,fine_points,.1,300);
      if(mode=='X'&&live_trace&&std::set<size_t>{0,40,80,119,159,199}.count(frame_number)){
        static std::ofstream fixed(std::getenv("REP_FIXED"));
        for(char test:{'A','B','C'}){
          auto c=coarse_points,f=fine_points;
          if(test!='A'&&live_trace->frame.offer){
            c=bievr::Pointcloud();f=bievr::Pointcloud();
            bievr::chooseRep(*map,seed,high,c,f,.1,300,live_trace->frame.proposed,frame_number,test);
          }
          if(c.size()!=coarse_points.size()||f.size()!=fine_points.size())throw std::runtime_error("counts");
          for(size_t k=0;k<f.size();k++)if((f[k]-fine_points[k]).squaredNorm()!=0)throw std::runtime_error("dense identity");
          std::set<size_t> keys;
          for(size_t k=0;k<c.size();k++){
            size_t key=map->hashIndex(seed*c[k]);
            if(key!=map->hashIndex(seed*coarse_points[k])||!keys.insert(key).second)throw std::runtime_error("coverage");
          }
          auto pts=f+c;
          bievr::RegistrationConfig config;
          bievr::LsqRegistration solve(*map,pts,config);
          auto result=solve.computeTransformation(seed);
          fixed<<std::setprecision(17)<<frame_number<<','<<trace_stamp<<','<<test<<','<<pts.size()<<','<<solve.numEffectivePoints();
          for(int i=0;i<3;i++)fixed<<','<<result.translation()[i];
          fixed<<std::endl;
        }
      }''')
s=edit(s,'{"east","west","turn"}','{"east","west"}')
p.write_text(s)
