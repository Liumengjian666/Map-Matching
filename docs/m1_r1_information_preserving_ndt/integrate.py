"""Assemble a private overlay without editing the frozen workspaces."""
from pathlib import Path
import shlex
import shutil
import sys

base, out = map(Path, sys.argv[1:])
here = Path(__file__).resolve().parent
out.mkdir(parents=True, exist_ok=True)
for relative in ("tracker.cpp", "pclomp", "kkl", "hdl_localization",
                 "bias_fine.hpp", "fine_online.hpp", "range_geometry.hpp",
                 "recovery.hpp", "strong_ndt.hpp"):
    src, dest = base / relative, out / relative
    if src.is_dir():
        shutil.copytree(src, dest, dirs_exist_ok=True)
    else:
        shutil.copy2(src, dest)


def replace_once(code, old, new):
    if code.count(old) != 1:
        raise ValueError(f"Frozen source changed: {old}")
    return code.replace(old, new)


causal = (base / "causal.cpp").read_text()
causal = replace_once(causal, "int main(int argc,char** argv) {", """
#include "selection.hpp"
#include "fixed.hpp"

int main(int argc,char** argv) {""")
causal = replace_once(causal,
    '    if(argc>1&&std::string(argv[1])=="refine")return refine_frozen(argc,argv);',
    '''    if(argc==4 && std::string(argv[1])=="m1-fixed") return m1::fixedExperiment(argv[2],argv[3]);
    if(argc>1&&std::string(argv[1])=="refine")return refine_frozen(argc,argv);''')
causal = replace_once(causal, "    auto* ndt=gicp_baseline?nullptr:new InstrumentedScorer(target);",
    '''    const auto m1_method=t10::option("M1_METHOD","OFF");
    const double m1_fraction=std::stod(t10::option("M1_FRACTION","0.5"));
    const unsigned m1_seed=std::stoul(t10::option("M1_SEED","7"));
    need(m1_method=="OFF" || (mode=="T5_A" &&
         (m1_method=="M1" || m1_method=="VOXEL" || m1_method=="RANDOM")),
         "M1 requires frozen native mode");
    need(m1_fraction>0 && m1_fraction<=1,"invalid M1 fraction");
    auto* ndt=gicp_baseline?nullptr:new m1::Matcher(target);
    std::ofstream m1_log;
    if(m1_method!="OFF") {
      m1_log.open(out/"selection.csv");
      m1_log<<"frame,stamp_ns,available,actual_ndt_input,selection_ms,query_ms,queries,worst,weak,fallback,map_updates,ndt_ms\\n";
    }''')
causal = replace_once(causal, "        tracker.correct(stamp,scan);",
    '''        m1::Selection chosen;
        if(m1_method!="OFF") chosen=m1::select(*ndt,scan,pred,m1_method,m1_fraction,m1_seed,true);
        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;
        if(m1_method!="OFF" && t10::option("M1_VISUAL","0")=="1") {
          Cloud discarded;
          discarded.reserve(chosen.removed.size());
          for(int id:chosen.removed) discarded.push_back((*scan)[id]);
          auto save=[&](const char* kind,const Cloud& points) {
            std::ofstream xyz(out/(std::to_string(ns)+kind+".xyz"),std::ios::binary);
            for(const auto& p:points) {
              const float q[3]={p.x,p.y,p.z};
              xyz.write(reinterpret_cast<const char*>(q),sizeof(q));
            }
            if(!xyz) throw std::runtime_error("M1 visualization output failed");
          };
          save("_keep",*actual_scan);
          save("_drop",discarded);
        }
        const auto align_start=Clock::now();
        tracker.correct(stamp,actual_scan);
        if(m1_method!="OFF") m1_log<<frame<<','<<ns<<','<<scan->size()<<','<<actual_scan->size()<<','
          <<chosen.selection_ms<<','<<chosen.query_ms<<','<<chosen.queries<<','<<chosen.worst<<','
          <<chosen.weak<<','<<chosen.fallback<<','<<tracker.map_updates-before<<','<<elapsed(align_start)*1000<<'\\n'<<std::flush;''')
causal = replace_once(causal, "base_score.native=probability*scan->size();",
    'base_score.native=probability*ndt->getInputSource()->size();')
(out/"causal.cpp").write_text(causal)
compiler = (base/"compiler.sh").read_text()
compiler = compiler.replace(' -I"$out"', ' -I"$out" -I'+shlex.quote(str(here)), 1)
(out/"compiler.sh").write_text(compiler)
