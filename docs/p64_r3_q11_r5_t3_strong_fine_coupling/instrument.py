"""Integrate T3 through the frozen single-map-update decision hook."""
import argparse
from pathlib import Path



def patch(text, old, new):
    if text.count(old)!=1:
        raise ValueError(f"ambiguous integration point {old}")
    return text.replace(old,new)


def build(inp,out):
    text=inp.read_text()
    text='#include "fine_online.hpp"\n'+text
    text=patch(text,'||mode.rfind("R4_",0)==0,"bad mode"',
              '||mode.rfind("R4_",0)==0||mode.rfind("T3_",0)==0,"bad mode"')
    text=patch(text,'    InstrumentedScorer searcher(target);','''    InstrumentedScorer searcher(target);
    const bool t3_mode=mode.rfind("T3_",0)==0;
    std::unique_ptr<t3::FineMap> t3_map;
    std::unique_ptr<t3::Native> t3_native;
    if(t3_mode) {
      const char* path=std::getenv("T3_FINE_TILE");
      need(path!=nullptr,"T3_FINE_TILE required");
      t3_map.reset(new t3::FineMap(path));
      t3_native.reset(new t3::Native(target));
    }
    auto t3_log=file(out/"t3_events.csv","frame,stamp_ns,arm,trigger,admitted,ratio,hits,retained,coarse_steps,fine_hits,selection_s,coarse_s,fine_s,weak_shift,strong_shift,same_u_cost_delta,coarse_pose,fine_pose");''')
    text=patch(text,'       orientation,2.0);','       orientation,0.0);')
    text=patch(text,'        if(mode!="OFF") {','''        if(t3_mode){
          const auto z=t3::decide(*t3_native,*t3_map,raw,scan,base,initial,mode);
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted && z.fine.allFinite()){
            update=z.fine; actual=proposal="T3_FINE";
          }
          if(z.admitted || z.trigger){
            const auto event=out/("r2_"+std::to_string(frame));
            fs::create_directories(event);
            std::ofstream cand(event/"slots.tsv");
            std::ofstream axis_file(event/"axis.tsv");
            axis_file<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\\n";
            std::ofstream pred_file(event/"pred.tsv");
            pred_file<<base<<'\\n';
            int k=0;
            for(const auto& p:{base,z.coarse,z.fine}){
              cand<<k++<<" 0 "<<base_score.native<<" 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)cand<<' '<<p(a,b);
              cand<<'\\n';
            }
          }
          t3_log<<frame<<','<<ns<<','<<mode<<','<<z.trigger<<','<<z.admitted<<','<<z.ratio<<','<<z.hits<<','<<z.retained<<','<<z.coarse_steps<<','
                <<z.finest<<','<<z.selection<<','<<z.coarse_s<<','<<z.fine_s<<','<<z.weak_shift<<','<<z.strong_shift<<','<<z.same_u_cost_delta<<',';
          list(t3_log,z.coarse);t3_log<<',';list(t3_log,z.fine);t3_log<<'\\n';
          decision_s=elapsed(begun);
          return true;
        }
        if(mode!="OFF") {''')
    out.write_text(text)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args();build(a.source,a.output)
