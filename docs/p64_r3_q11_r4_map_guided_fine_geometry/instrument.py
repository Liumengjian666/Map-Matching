"""Use the R3 runner with frozen H0 fallback and a separate H1 proposal bank."""
from pathlib import Path
import subprocess
import sys

here=Path(__file__).resolve().parent
prior=here.parent/"p64_r3_q11_r3_discriminative_fine_structure"
out=Path(sys.argv[2])
subprocess.run([sys.executable,str(prior/"instrument.py"),sys.argv[1],str(out)],check=True)
s=out.read_text()
s=s.replace('mode.rfind("R3_",0)==0','mode.rfind("R4_",0)==0')
def patch(a,b):
    global s
    if s.count(a)!=1:
        raise ValueError(a)
    s=s.replace(a,b)
patch('              const auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls,radius,bank);',
'''              const bool guided=mode.rfind("R4_",0)==0;
              auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls,guided?.50:radius,guided?0:bank);
              int default_slot=-1;
              if(!slots.empty()&&guided) {
                auto base_it=std::max_element(slots.begin(),slots.end(),[](const auto& a,const auto& b){return a.reward<b.reward;});
                const Pose fallback=base_it->t;
                if(radius>.51) {
                  const auto extra=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,std::max(.0,limit-elapsed(begun))),calls,radius,0);
                  for(const auto& c:extra) {
                    auto same=std::find_if(slots.begin(),slots.end(),[&](const auto& x) {
                      return distance(x.t,c.t)<.018 && angle(x.t,c.t)<.20;
                    });
                    if(same==slots.end())slots.push_back(c);
                  }
                }
                std::stable_sort(slots.begin(),slots.end(),[](const auto& a,const auto& b){return a.u<b.u;});
                reassign_modes(slots,.20);
                for(int i=0;i<int(slots.size());++i)if((slots[i].t.array()==fallback.array()).all()){default_slot=i;break;}
                need(default_slot>=0,"R4 lost H0 anchor");
              }''')
patch('                Pose pick=slots[win].t;','''                if(guided&&mode!="R4_B2")win=default_slot;
                Pose pick=slots[win].t;''')
patch('                if(mode.rfind("R4_",0)==0) {','''                if(guided) {
                  std::ofstream default_file(event/"base.txt");default_file<<default_slot<<'\\n';default_file.close();
                }
                if(guided&&mode!="R4_B2") {''')
patch('                  if(mode=="R3_E")arm="D1";\n                  if(mode=="R3_F")arm="D2";\n                  if(mode=="R3_G")arm="D3";\n                  if(mode=="R3_H")arm="J4";',
'''                  if(mode=="R4_D")arm="D1";
                  if(mode=="R4_E")arm="D2";
                  if(mode=="R4_F")arm="D5";
                  if(mode=="R4_G")arm="D5J";''')
out.write_text(s)
