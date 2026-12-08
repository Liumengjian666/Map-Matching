"""Add evaluation-only arms to the frozen M1-R1 causal replay source."""
import sys
from pathlib import Path

old,dest=map(Path,sys.argv[1:])
s=old.read_text()
def once(a,b):
    global s
    if s.count(a)!=1: raise ValueError(f'Unexpected frozen source for {a!r}')
    s=s.replace(a,b,1)
once('#include "fixed.hpp"','#include "fixed.hpp"\n#include "evaluation_hooks.hpp"')
once('  try {\n    if(argc==4', '''  try {
    if(argc==3&&std::string(argv[1])=="m8-calibrate")return m8::calibrate(argv[2]);
    if(argc==4&&std::string(argv[1])=="m8-init")return m8::bootstrap(argv[2],argv[3]);
    if(argc==6&&std::string(argv[1])=="m8-fixed")return m8::fixed(argv[2],argv[3],argv[4],std::stof(argv[5]));
    if(argc==4''')
once('m1_method=="VOXEL" || m1_method=="RANDOM"','m1_method=="VOXEL_ONCE" || m1_method=="RMS" || m1_method=="RANDOM"')
once('    if(m1_method!="OFF") {\n      m1_log.open', '''    if(ndt)ndt->setNumThreads(8);
    const float rms_lambda=std::stof(t10::option("M8_RMS_LAMBDA","0.004"));
    auto m8_timing=file(out/"sampling_timing.csv","frame,stamp_ns,available,actual_ndt_input,selection_ms,query_ms,ndt_ms,correct_ms,converged,iterations,fallback");
    if(m1_method!="OFF") {
      m1_log.open''')
once('if(m1_method!="OFF") chosen=m1::select(*ndt,scan,pred,m1_method,m1_fraction,m1_seed,true);\n        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;', '''chosen=m8::sampler(*ndt,scan,pred,m1_method,m1_seed,rms_lambda);
        const auto actual_scan=chosen.selected;''')
once('        tracker.correct(stamp,actual_scan);\n        if(m1_method!="OFF")', '''        tracker.correct(stamp,actual_scan);
        const double correction_ms=elapsed(align_start)*1000;
        base=ndt->getFinalTransformation();
        iter=ndt->getFinalNumIteration();
        probability=ndt->getTransformationProbability();
        converged=ndt->hasConverged();
        m8_timing<<frame<<','<<ns<<','<<scan->size()<<','<<actual_scan->size()<<','<<chosen.selection_ms<<','
          <<chosen.query_ms<<','<<t8p::totals[t8p::Native][t8p::Wall]*1e-6<<','<<correction_ms<<','<<converged<<','<<iter<<','<<chosen.fallback<<'\\n';
        if(m1_method!="OFF")''')
dest.write_text(s)
