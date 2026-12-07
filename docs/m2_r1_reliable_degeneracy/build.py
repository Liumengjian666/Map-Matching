#!/usr/bin/env python3
"""Build the read-only M2 hook against the frozen M1-R2 native replay."""
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

base,out,r1=map(lambda arg:Path(arg).resolve(),sys.argv[1:])
here=Path(__file__).resolve().parent
out.mkdir(parents=True,exist_ok=True)
for rel in ("tracker.o","gicp.o","pclomp","kkl","hdl_localization","bias_fine.hpp","fine_online.hpp","range_geometry.hpp","recovery.hpp","strong_ndt.hpp"):
    source,dest=base/rel,out/rel
    if source.is_dir():shutil.copytree(source,dest,dirs_exist_ok=True)
    else:shutil.copy2(source,dest)

def replace(code,old,new):
    if code.count(old)!=1:raise RuntimeError("Frozen anchor missing: "+old)
    return code.replace(old,new)

selection=(r1/"selection.hpp").read_text()
selection=replace(selection,"class Matcher : public InstrumentedScorer {",
    '''inline thread_local const void* m2_context=nullptr;
inline thread_local void (*m2_donate)(const void*,const std::vector<PointMoment>&)=nullptr;

class Matcher : public InstrumentedScorer {''')
selection=replace(selection,"    return output;\n  }",
    "    if(m2_donate) m2_donate(m2_context,output);\n    return output;\n  }")
(out/"selection.hpp").write_text(selection)
cpp=(base/"causal.cpp").read_text()
cpp=replace(cpp,'#include "r2_fixed.hpp"','#include "r2_fixed.hpp"\n#include "m2_pipeline.hpp"\n#include "m2_fixed.hpp"')
cpp=replace(cpp,'    if(argc==4 && std::string(argv[1])=="r2-fixed")',
    '    if(argc==4 && std::string(argv[1])=="m2-fixed") return m2::fixed(argv[2],argv[3]);\n    if(argc==4 && std::string(argv[1])=="r2-fixed")')
cpp=replace(cpp,'    t10::native.solver=ndt;',
    '''    t10::native.solver=ndt;
    std::unique_ptr<m2::Observation> m2_observation;
    if(t10::option("M2_ENABLE","0")=="1") {
      need(mode=="T5_A","M2 supports frozen NDT mode only");
      m2_observation=std::make_unique<m2::Observation>(out,t10::option("M2_POST","0")=="1",
        t10::option("M2_FINE_TILE",""),m1_method!="OFF");
    }''')
cpp=replace(cpp,'        m1::Selection chosen;',
    '        if(m2_observation) m2_observation->begin();\n        m1::Selection chosen;')
cpp=replace(cpp,'        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;',
    '''        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;
        if(m2_observation){
          m2_observation->end();
          m2_observation->before(frame,ns,pred,*ndt,scan,chosen.retained,actual_scan->size()!=scan->size());
        }''')
cpp=replace(cpp,'        tracker.correct(stamp,actual_scan);',
    '''        tracker.correct(stamp,actual_scan);
        const double m1_match_ms=elapsed(align_start)*1000.;
        if(m2_observation) m2_observation->after(frame,ns,ndt->getFinalTransformation(),*ndt,scan,raw);''')
cpp=replace(cpp,"<<elapsed(align_start)*1000<<','<<","<<m1_match_ms<<','<<")
(out/"causal.cpp").write_text(cpp)
compiler=(base/"compiler.sh").read_text()
compiler=compiler.replace(' -I"$out"',' -I"$out" -I'+shlex.quote(str(here)),1)
(out/"compiler.sh").write_text(compiler)
subprocess.run(["bash",str(out/"compiler.sh"),str(out)],check=True)
