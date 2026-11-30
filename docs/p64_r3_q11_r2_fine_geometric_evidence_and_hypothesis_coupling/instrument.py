"""Build a new correction-hook arm around the unchanged HDL tracker."""
import sys
from pathlib import Path

s=Path(sys.argv[1]).read_text()

def patch(a,b):
    global s
    if s.count(a)!=1:
        raise ValueError(a)
    s=s.replace(a,b)

patch('template<typename M>','#include "subspace.hpp"\n\ntemplate<typename M>')
patch('||mode=="Q10B_ICP_CONTROL","bad mode"', '||mode=="Q10B_ICP_CONTROL"||mode=="R2_NATIVE"||mode=="R2_FINE","bad mode"')
patch('    auto interventions=file','    auto r2=file(out/"r2_events.csv","frame,trigger,calls,slots,modes,winner,actual,elapsed_s,pose");\n    auto interventions=file')
patch('          if(mode=="Q10B_ICP_CONTROL") {',r'''          if(mode=="R2_NATIVE"||mode=="R2_FINE") {
            const double jump=angle(pred,base);
            if(jump>15. || weak || frame==force) {
              trigger=jump>15.?"ROTATION_JUMP":weak?"LOCAL_WEAK":"FORCED";
              const auto anchor_score=searcher.fixed(*scan,pred,&native_points);
              if(anchor_score.associated<24) {
                r2<<frame<<','<<trigger<<",0,0,0,-1,NATIVE_LOW_ANCHOR,"<<elapsed(begun)<<',';list(r2,base);r2<<'\n';
                return true;
              }
              const auto anchor_info=local_information(searcher,*scan,pred,native_points);
              int calls=0,win=-1;
              const char* configured=std::getenv("R2_SEARCH_S");
              const double search_limit=configured?std::stod(configured):1.5;
              need(search_limit>0&&search_limit<=5,"invalid R2_SEARCH_S");
              const auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls);
              std::set<int> modes;
              for(const auto& c:slots) modes.insert(c.mode);
              if(!slots.empty()) {
                win=int(std::max_element(slots.begin(),slots.end(),[](const auto& a,const auto& b){
                  return a.reward<b.reward;
                })-slots.begin());
                Pose pick=slots[win].t;
                actual=proposal="R2_SUBSPACE";
                const auto event=out/("r2_"+std::to_string(frame));
                fs::create_directory(event);
                std::ofstream f(event/"slots.tsv");
                f<<std::setprecision(12);
                for(const auto& c:slots) {
                  f<<c.mode<<' '<<c.u<<' '<<c.reward<<' '<<c.support;
                  for(int i=0;i<4;++i)for(int j=0;j<4;++j)f<<' '<<c.t(i,j);
                  f<<'\n';
                }
                f.close();
                {
                  std::ofstream axis_file(event/"axis.tsv");
                  axis_file<<std::setprecision(12)<<anchor_info.basis.col(0).transpose()<<'\n';
                }
                if(mode=="R2_FINE") {
                  const char* fine_map=std::getenv("R2_FINE_MAP");
                  need(fine_map!=nullptr,"R2_FINE_MAP required");
                  const double left=limit-elapsed(begun);
                  if(left>.1) {
                    const std::string command="OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 timeout "+std::to_string(left)
                        +" /usr/bin/python3 "+quote(helper)+" "+quote(event)+" "+quote(fs::absolute(dir/scan_file))
                        +" "+quote(fine_map)+" > "+quote(event/"fine.log")+" 2>&1";
                    if(std::system(command.c_str())==0 && within()) {
                      std::ifstream result(event/"winner.tsv");
                      int choice=-1;
                      Pose validated;
                      bool ok=bool(result>>choice);
                      for(int i=0;i<4;++i)for(int j=0;j<4;++j)ok=ok&&bool(result>>validated(i,j));
                      if(ok&&choice>=0&&choice<int(slots.size())&&validated.allFinite()&&
                         distance(validated,slots[choice].t)<=.08&&angle(validated,slots[choice].t)<=1.) {
                        pick=validated;win=choice;actual=proposal="R2_FINE";
                      }
                    }
                  }
                }
                update=pick;
              }
              search_s=elapsed(begun);
              r2<<frame<<','<<trigger<<','<<calls<<','<<slots.size()<<','<<modes.size()<<','<<win<<','<<actual<<','<<search_s<<',';
              list(r2,update);r2<<'\n';
            }
            return true;
          }
          if(mode=="Q10B_ICP_CONTROL") {''')
patch('#include <functional>','#include <functional>\n#include <set>')
Path(sys.argv[2]).write_text(s)
