"""Extend the R2 isolated causal wrapper. Preserve its NDT/UKF correction."""
from pathlib import Path
import subprocess
import sys

here=Path(__file__).resolve().parent
prior=here.parent/"p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling"
out=Path(sys.argv[2])
subprocess.run([sys.executable,str(prior/"instrument.py"),sys.argv[1],str(out)],check=True)
s=out.read_text()
def replace(a,b):
    global s
    if s.count(a)!=1:
        raise ValueError(a)
    s=s.replace(a,b)

replace('#include "subspace.hpp"','#include "subspace.hpp"\n#include "socket_client.hpp"')
replace('||mode=="R2_FINE","bad mode"', '||mode=="R2_FINE"||mode.rfind("R3_",0)==0,"bad mode"')
replace('if(mode=="R2_NATIVE"||mode=="R2_FINE") {','if(mode=="R2_NATIVE"||mode=="R2_FINE"||mode.rfind("R3_",0)==0) {')
replace('              const auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls);',
'''              const char* variant=std::getenv("R3_BANK");
              const int bank=variant?std::stoi(variant):0;
              const double rot_fraction=anchor_info.basis.col(0).tail<3>().squaredNorm();
              // Same IMU innovation as the trigger, in the existing 5 m/rad chart.
              const double radius=(bank>0 && jump>15. && rot_fraction>.5)?
                    std::clamp(5.*jump/57.29577951308232*.70,.50,1.65):.50;
              const auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls,radius,bank);''')
replace('                if(mode=="R2_FINE") {','''                if(mode.rfind("R3_",0)==0) {
                  if(std::getenv("R3_EXPORT_STRONG"))
                    pcl::io::savePCDFileBinary((event/"strong.pcd").string(),*scan);
                  std::ofstream predfile(event/"pred.tsv");
                  predfile<<std::setprecision(14)<<pred<<'\\n';predfile.close();
                  const char* address=std::getenv("R3_SOCKET");
                  need(address!=nullptr,"R3_SOCKET required");
                  std::string arm="D0";
                  if(mode=="R3_E")arm="D1";
                  if(mode=="R3_F")arm="D2";
                  if(mode=="R3_G")arm="D3";
                  if(mode=="R3_H")arm="J4";
                  if(ask_r3(address,event,fs::absolute(dir/scan_file),arm,limit-elapsed(begun))&&within()) {
                    std::ifstream result(event/"winner.tsv");
                    int choice=-1;
                    Pose v;
                    bool ok=bool(result>>choice);
                    for(int i=0;i<4;++i)for(int j=0;j<4;++j)ok=ok&&bool(result>>v(i,j));
                    if(ok&&choice>=0&&choice<int(slots.size())&&v.allFinite()&&distance(v,slots[choice].t)<=.11&&angle(v,slots[choice].t)<=2.) {
                      pick=v;win=choice;actual=proposal=mode;
                    }
                  }
                }
                if(mode=="R2_FINE") {''')
replace("      ++frame;","      poses.flush(); actions.flush(); r2.flush(); interventions.flush();\n      ++frame;")
out.write_text(s)
