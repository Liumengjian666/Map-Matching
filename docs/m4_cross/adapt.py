from pathlib import Path
h=Path.home()/'m4_handoff_ws/docs/m4_state_handoff'
r=Path('../../run')
s=(h/'localizer.cpp').read_text()
def sub(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
sub('#include "m2.hpp"','#include "m2.hpp"\n#include "bridge.h"\nstatic std::ofstream scaleLog;')
sub('    native.configure(target,1.,threads);','''    if(arms!="X"&&arms!="Y") throw std::runtime_error("one arm");
    build8(&target->front().x,target->size(),sizeof(Point)/4,arms=="Y",out.c_str());
    check8();
    scaleLog.open(out+"/scale.csv");
    scaleLog<<"frame,start,end,mass,moves,fine,queries\\n"<<std::setprecision(17);
    native.configure(target,1.,threads);''')
sub('    }else{\n      Pose initial=guess;', '''    }else if(arm=='X'||arm=='Y'){
      auto a=align8(&source->front().x,source->size(),sizeof(Point)/4,guess.data(),final_transformation_.data());
      stats.effective=a.hits;
      stats.iterations=a.it;
      stats.converged=a.hits>=250&&final_transformation_.allFinite()&&std::abs(final_transformation_.topLeftCorner<3,3>().determinant()-1)<.001;
      scaleLog<<frame_number<<','<<a.start<<','<<a.end<<','<<a.mass<<','<<a.moves<<','<<a.fine<<','<<a.queries<<'\\n';
    }else{
      Pose initial=guess;''')
sub('matcher.inspect_now=testing&&(frame%25==0);','matcher.inspect_now=false;')
(r/'cross.cpp').write_text(s)
b=(h/'build.sh').read_text().replace('root=$PWD','root=$HOME/m4_handoff_ws').replace('cd "$(dirname "$0")/../.."','cd "$(dirname "$0")/.."').replace('"$docs/localizer.cpp"','-Idocs/m4_cross run/cross.cpp "$HOME/m4_r9_ws/run/build/mix.o"')
(r/'compile.sh').write_text(b)
