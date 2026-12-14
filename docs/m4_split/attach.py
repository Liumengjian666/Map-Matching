from pathlib import Path
p=Path('run/closure_localizer.cpp')
s=p.read_text()
def edit(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
edit('#include "surface.hpp"','#include "surface.hpp"\n#include "joint.hpp"')
edit('  surface::Objective surfaceObjective','  std::unique_ptr<exclusive::Support> split_index;\n  surface::Objective surfaceObjective')
edit('    setInputTarget(target);\n  }\n  std::unique_ptr<exclusive::Support>', '''    setInputTarget(target);
    if(const char* dir=std::getenv("SPLIT_DIR")){
      split_index=std::make_unique<exclusive::Support>(target_cells_,*target,dir);
    }
  }
  std::unique_ptr<exclusive::Support>''')
edit('      if(live_trace){\n        bievr::ObservedRegistration',r'''      const char mode=std::getenv("SPLIT_MODE")?*std::getenv("SPLIT_MODE"):'A';
      bool joint_ok=true;
      auto joint=[&](char which,bievr::MatchTrace& tr){
        const auto d=live_trace->frame.proposed;
        if(!d.allFinite()||std::abs(d.norm()-1)>1e-6)throw std::runtime_error("direction");
        Eigen::Matrix3d P=Eigen::Matrix3d::Identity();
        if(which=='C')P-=d*d.transpose();
        splitreg::Joint model{*map,*native.split_index,chosen,fine_points.size(),seed,P};
        auto z=model.solve(tr);
        static std::ofstream out(std::string(std::getenv("SPLIT_DIR"))+"/joint.csv");
        out<<std::setprecision(17)<<trace_stamp<<','<<frame_number<<','<<which<<','<<z.fine<<','<<z.coarse<<','<<z.tries<<','<<z.accepted<<','<<z.rejected<<','<<z.submit<<','<<tr.size<<','<<m2native::hashPoints(fine_points,coarse_points);
        for(int k=0;k<3;k++)out<<','<<z.pose.translation()[k];
        out<<','<<tr.iterations[0].count<<','<<tr.iterations[0].H.norm()<<'\n';
        return z;
      };
      if(live_trace&&live_trace->frame.offer&&(mode=='B'||mode=='C')){
        auto z=joint(mode,live_trace->trace);
        live_trace->frame.fitted=z.pose;
        final_transformation_=z.pose.matrix().cast<float>();
        stats.effective=z.fine+z.coarse;
        stats.iterations=live_trace->trace.size;
        joint_ok=z.submit;
      }else if(live_trace){
        if(mode=='X'&&live_trace->frame.offer&&std::set<size_t>{0,40,80,119,159,199}.count(frame_number)){
          for(char test:{'B','C'}){
            bievr::MatchTrace tmp;
            joint(test,tmp);
          }
        }
        bievr::ObservedRegistration''')
edit('      stats.converged=stats.effective>0&&final_transformation_.allFinite();','      stats.converged=joint_ok&&stats.effective>0&&final_transformation_.allFinite();')
edit('{"east","west","turn"}','{"east","west"}')
p.write_text(s)
p=Path('run/closure_normal.hpp')
p.write_text(p.read_text().replace('matcher.stats.selected,corrections','matcher.stats.fine,corrections'))
