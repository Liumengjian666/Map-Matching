"""Connect real candidates and the precision gate to the inherited UKF hook."""
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"p64_r3_q11_r5_t3_strong_fine_coupling"))
from instrument import patch

p=Path(sys.argv[1])
s=p.read_text().replace('#include "fine_online.hpp"','#include "bias_fine.hpp"')
s=patch(s,'||mode.rfind("T3_",0)==0,"bad mode"', '||mode.rfind("T3_",0)==0||mode.rfind("T4_",0)==0,"bad mode"')
s=patch(s,'const bool t3_mode=mode.rfind("T3_",0)==0;', '''const bool t4_mode=mode.rfind("T4_",0)==0;
    const bool t3_mode=mode.rfind("T3_",0)==0||t4_mode;
    auto t4_log=file(out/"t4_events.csv","frame,stamp_ns,trigger,admitted,ratio,hits,retained,local_pass,guard,switched,submitted_switch,candidates,modes,local_before,local_after,retention,guard_m,guard_deg,guard_cost,detect_s,selection_s,profile_s,bank_s,compare_s,fine_s,guard_s,queries,coarse_pose,submitted_pose");
    auto t4_bank=file(out/"t4_candidates.csv","frame,index,u_m,cost,kkt,pose");
    auto t4_compare=file(out/"t4_comparison.csv","frame,index,common,detail,blocks,diff_blocks,all_delta,fine_delta,reliable_delta,reliable_base");
    double t4_last_time=0.,t4_speed=0.;
    Pose t4_previous=Pose::Identity();''')
s=patch(s,'        if(t3_mode){','''        if(t4_mode){
          const double now=ns*1e-9;
          const double dt=t4_last_time>0.?now-t4_last_time:.10;
          if(t4_last_time>0.&&dt>0.)
            t4_speed=(initial.block<3,1>(0,3)-t4_previous.block<3,1>(0,3)).norm()/dt;
          t4_last_time=now;t4_previous=initial;
          const auto z=t4::decide(*t3_native,*t3_map,raw,scan,base,initial,mode.back(),t4_speed,dt);
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted&&z.final.allFinite()){
            update=z.final;actual=proposal="T4_FINE";
          }
          t4_log<<frame<<','<<ns<<','<<z.trigger<<','<<z.admitted<<','<<z.ratio<<','<<z.hits<<','<<z.retained<<','<<z.fine.pass<<','
                <<z.guard<<','<<z.switched<<','<<(z.switched&&z.admitted)<<','<<z.grid.size()<<','<<z.comparisons.size()+!z.grid.empty()<<','
                <<z.fine.before<<','<<z.fine.after<<','<<z.fine.retention<<','<<z.guard_m<<','<<z.guard_deg<<','<<z.guard_cost<<','
                <<z.detect_s<<','<<z.selection_s<<','<<z.profile_s<<','<<z.bank_s<<','<<z.compare_s<<','<<z.fine_s<<','<<z.guard_s<<','<<z.fine.queries<<',';
          list(t4_log,z.coarse);t4_log<<',';list(t4_log,update);t4_log<<'\\n';
          for(std::size_t i=0;i<z.grid.size();++i){
            const auto& k=z.grid[i];t4_bank<<frame<<','<<i<<','<<k.u<<','<<k.cost<<','<<k.kkt<<',';
            list(t4_bank,t3_native->transform(k.x));t4_bank<<'\\n';
          }
          for(const auto& row:z.comparisons){
            const auto& c=row.second;t4_compare<<frame<<','<<row.first<<','<<c.common<<','<<c.detail<<','<<c.blocks<<','<<c.diff_blocks<<','
              <<c.all<<','<<c.fine<<','<<c.reliable<<','<<c.reliable_base<<'\\n';
          }
          if(z.trigger){
            const auto event=out/("r2_"+std::to_string(frame));
            fs::create_directories(event);
            if(std::getenv("T4_VISUALIZE")&&z.coarse_source){
              const auto source=t4::fine_source(*raw);
              const auto base_to_map=z.coarse;
              t3::Cloud retained,removed,query_hits,map_hits;
              std::vector<unsigned char> selected(source->size());
              for(const auto& sample:z.fine.selected)selected[sample.id]=1;
              for(const auto& hit:z.fine.original){
                auto p=(*source)[hit.id];
                p.getVector3fMap()=base_to_map.block<3,3>(0,0)*p.getVector3fMap()+base_to_map.block<3,1>(0,3);
                if(selected[hit.id])retained.push_back(p);
                else removed.push_back(p);
                if(hit.detail&&selected[hit.id]){
                  query_hits.push_back(p);
                  p.getVector3fMap()=hit.q.cast<float>();
                  map_hits.push_back(p);
                }
              }
              const auto save=[&](const std::string& name,const t3::Cloud& cloud){
                if(!cloud.empty())pcl::io::savePCDFileBinary((event/(name+".pcd")).string(),cloud);
              };
              save("strong",*z.coarse_source);
              save("retained",retained);
              save("removed",removed);
              save("matches_scan",query_hits);
              save("matches_map",map_hits);
            }
            std::ofstream slots(event/"slots.tsv");
            std::ofstream axis_file(event/"axis.tsv");
            std::ofstream pred_file(event/"pred.tsv");
            axis_file<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\\n";
            pred_file<<base<<'\\n';
            for(std::size_t i=0;i<z.grid.size();++i){
              const auto& k=z.grid[i];const auto pose=t3_native->transform(k.x);
              slots<<i<<' '<<k.u<<' '<<-k.cost<<' '<<k.kkt;
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<pose(a,b);
              slots<<'\\n';
            }
            if(z.grid.empty())for(const auto& pose:{base,z.coarse,update}){
              slots<<"0 0 0 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<pose(a,b);
              slots<<'\\n';
            }
          }
          decision_s=elapsed(begun);
          return true;
        }
        if(t3_mode){''')
s=s.replace('t4_previous=Pose::Identity()', 't4_previous=t3::Pose::Identity()')
s=s.replace('    Pose t4_previous=', '    t3::Pose t4_previous=')
s=patch(s,'    double t4_last_time=0.,t4_speed=0.;',
        '    auto t4_filter_time=file(out/"t4_filter_tail.csv","frame,backend_tail_s");\n    double t4_last_time=0.,t4_speed=0.;')
s=patch(s,'      const auto ndt_begin=Clock::now();',
        '      auto t4_return=Clock::time_point{};\n      const auto ndt_begin=Clock::now();')
s=s.replace('          decision_s=elapsed(begun);\n          return true;',
            '          decision_s=elapsed(begun);\n          t4_return=Clock::now();\n          return true;',1)
s=patch(s,'        return actual!="PROPAGATE";',
        '        t4_return=Clock::now();\n        return actual!="PROPAGATE";')
s=patch(s,'      tracker.correct(stamp,scan);',
        "      tracker.correct(stamp,scan);\n      if(t4_return!=Clock::time_point{})t4_filter_time<<frame<<','<<elapsed(t4_return)<<'\\n';")
p.write_text(s)
