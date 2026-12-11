from pathlib import Path

path=Path("run/closure_localizer.cpp")
source=path.read_text()

def patch(a,b):
    global source
    if source.count(a)!=1:
        raise ValueError(a)
    source=source.replace(a,b,1)

patch('#include "surface.hpp"', '#include "surface.hpp"\n#include "support.hpp"')
patch('  surface::Objective surfaceObjective', '''  exclusive::Grid& targetGrid(){return target_cells_;}
  surface::Objective surfaceObjective''')
patch('    const auto source=cloudOf(chosen);', '''    if(const char* folder=std::getenv("U_SUPPORT_DIR")){
      static const std::set<size_t> frames{75,2524,2548,2557,2580,2605};
      if(arm=='F'&&frames.count(frame_number)){
        static exclusive::Support audit(native.targetGrid(),*native.getInputTarget(),folder);
        audit.write(frame_number,trace_stamp,"seed",seed,*map,chosen,true);
        if(const char* path=std::getenv("U_REFERENCE_FIXTURE")){
          std::ifstream ref(path);
          uint64_t stamp;
          V3 xyz;
          while(ref>>stamp>>xyz.x()>>xyz.y()>>xyz.z())if(stamp==trace_stamp){
            auto alternative=seed;
            alternative.translation()=xyz.cast<double>();
            audit.write(frame_number,trace_stamp,"reference_position_causal_attitude",alternative,*map,chosen,false);
            break;
          }
        }
      }
    }
    const auto source=cloudOf(chosen);''')
path.write_text(source)
