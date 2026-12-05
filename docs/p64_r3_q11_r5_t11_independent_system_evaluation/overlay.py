"""T11 instrumentation, public test injection parameters and independent PCL baseline."""
from pathlib import Path
import sys

folder=Path(sys.argv[1])
path=folder/"causal.cpp"
text=path.read_text()


def replace(original,new):
    global text
    if text.count(original)!=1:
        raise ValueError(original)
    text=text.replace(original,new)


replace('#include "recovery.hpp"', '''#include "recovery.hpp"
#include "gicp_interface.hpp"

static long t11_rss_kib() {
  std::ifstream proc("/proc/self/status");
  std::string line;
  while(std::getline(proc,line))
    if(line.rfind("VmRSS:",0)==0)return std::stol(line.substr(6));
  return -1;
}
''')
replace("    auto target=load(map);", '''    auto memory_log=file(out/"t11_index_memory.csv","stage,rss_kib");
    memory_log<<"before_map,"<<t11_rss_kib()<<'\\n';
    auto target=load(map);
    memory_log<<"after_map_load,"<<t11_rss_kib()<<'\\n';''')
replace("    auto* ndt=new InstrumentedScorer(target);\n    pcl::Registration<Point,Point>::Ptr registration(ndt);\n    t10::native.solver=ndt;",
'''    const bool gicp_baseline=mode=="T5_I";
    auto* ndt=gicp_baseline?nullptr:new InstrumentedScorer(target);
    pcl::Registration<Point,Point>::Ptr registration=
      gicp_baseline?make_gicp(target):pcl::Registration<Point,Point>::Ptr(ndt);
    t10::native.solver=ndt;
    memory_log<<"after_primary_index,"<<t11_rss_kib()<<'\\n';''')
replace("(t5_mode&&t5_arm!='A');", "(t5_mode&&t5_arm!='A'&&t5_arm!='I');")
replace('    const char* delta_setting=std::getenv("T5_DELTA");',
'''    memory_log<<"after_active_indexes,"<<t11_rss_kib()<<'\\n';
    auto stage_log=file(out/"t11_paths.csv","frame,stamp_ns,load_ms,voxel_ms,rss_kib");
    auto phase_log=file(out/"t11_policy.csv",
      "frame,stamp_ns,risk_state,reason,axis_x,axis_y,axis_z,trigger,admitted,switch,path");
    const char* delta_setting=std::getenv("T5_DELTA");''')
replace("      const auto raw=load(dir/scan_file);\n      const auto scan=downsample(raw);",
'''      const auto read_start=Clock::now();
      const auto raw=load(dir/scan_file);
      const auto voxel_start=Clock::now();
      const auto scan=downsample(raw);
      const double voxel_ms=elapsed(voxel_start)*1000;
      const double load_ms=std::chrono::duration<double,std::milli>(voxel_start-read_start).count();''')
replace("        const Eigen::Vector3f offset(float(t5_delta),0,0);",
'''        const float lateral=t10::option("T11_INJECTION_AXIS","X")=="Y"?1.f:0.f;
        const Eigen::Vector3f offset(float(t5_delta)*(1.f-lateral),float(t5_delta)*lateral,0);''')
replace("        iter=ndt->getFinalNumIteration();converged=ndt->hasConverged();probability=ndt->getTransformationProbability();",
'''        if(gicp_baseline){
          converged=registration->hasConverged();
          t4_return=Clock::now();
          if(!base.allFinite()||!converged){actual="PROPAGATE";return false;}
          return true;
        }
        iter=ndt->getFinalNumIteration();converged=ndt->hasConverged();probability=ndt->getTransformationProbability();''')
replace('          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");', """          phase_log<<frame<<','<<ns<<','<<t10::risk.state<<','<<t10::risk.reason
                   <<','<<z.axis.x()<<','<<z.axis.y()<<','<<z.axis.z()<<','<<z.trigger<<','<<z.admitted
                   <<','<<(z.admitted&&z.switched)<<','
                   <<(z.state=="PROBE_NO_COMPETITIVE_MODE"?"probe":z.trigger?"full":
                       t10::risk.state==1?"weak_low_risk":"normal")<<'\\n';
          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");""")
replace("      poses.flush(); actions.flush();",
'''      stage_log<<frame<<','<<ns<<','<<load_ms<<','<<voxel_ms<<','<<(frame%20==0?t11_rss_kib():-1)<<'\\n';
      poses.flush(); actions.flush();''')
path.write_text(text)
