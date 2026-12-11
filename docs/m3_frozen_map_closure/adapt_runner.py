#!/usr/bin/env python3
"""Create a bounded experiment runner from the frozen M4-R2 source."""
import subprocess
from pathlib import Path

base = "51a74bbb2930806268e036d85e1000d09e6ffac8"
out = Path("run")
out.mkdir(exist_ok=True)

def source(path):
    return subprocess.check_output(["git", "show", f"{base}:{path}"], text=True)

def replace(text, before, after):
    if text.count(before) != 1:
        raise ValueError(f"Expected exactly one anchor: {before}")
    return text.replace(before, after, 1)

text = source("docs/m4_state_handoff/localizer.cpp")
text = replace(text, "class Matcher : public Registration {", '#include "diagnostics.hpp"\n\nclass Matcher : public Registration {')
text = replace(text, "  size_t peer_budget=0;", "  size_t peer_budget=0;\n  double experiment_leaf=.25;")
text = replace(text, "    }else if(arm=='C'){", """    }else if(arm=='R'||arm=='S'){
      auto sample=closure::choose(*map,seed,high,arm,peer_budget,frame_number,experiment_leaf);
      chosen=std::move(sample.points);
      coarse_points=chosen;
    }else if(arm=='C'){""")
text = replace(text, "} else if(arm=='E'||arm=='F'||arm=='P'||arm=='I'){",
                       "} else if(arm=='E'||arm=='F'||arm=='P'||arm=='I'||arm=='R'||arm=='S'){")
text = replace(text, '    diagnostic=std::getenv("M4_SURFACE_DIAG")!=nullptr;', '''    diagnostic=false;
    if(std::getenv("M3_FIXED_PROBES")){
      sampling_fixed.open(out+"/sampling_fixed.csv");
      point_details.open(out+"/point_details.csv");
      if(!sampling_fixed||!point_details) throw std::runtime_error("Cannot open probe output");
      closure::setup(sampling_fixed,point_details);
    }''')
text = replace(text, "  size_t late_fork=0;",
                       "  size_t late_fork=0;\n  std::ofstream sampling_fixed,point_details;\n  double leaf=0.;")
text = replace(text, """        if(branch->matcher.arm=='D')d_budget=branch->matcher.stats.selected;""", """        if(branch->matcher.arm=='D'||branch->matcher.arm=='F')d_budget=branch->matcher.stats.selected;
        if(branch->matcher.arm=='F' && !leaf){
          std::ofstream calibration(out+"/voxel_calibration.csv");
          calibration<<"frame,id_budget,leaf_m,voxel_count\n";
          size_t closest=std::numeric_limits<size_t>::max();
          for(double candidate:{.15,.20,.25,.30}){
            bievr::Pointcloud sample;
            bievr::voxelDownsample(branch->matcher.high,sample,candidate);
            calibration<<frame<<','<<d_budget<<','<<candidate<<','<<sample.size()<<'\n';
            const auto difference=sample.size()>d_budget?sample.size()-d_budget:d_budget-sample.size();
            if(difference<closest){closest=difference;leaf=candidate;}
          }
          calibration<<"chosen,"<<d_budget<<','<<leaf<<",\n";
        }""".replace('"frame,id_budget,leaf_m,voxel_count\n"', '"frame,id_budget,leaf_m,voxel_count\\n"')
        .replace("<<'\n';", "<<'\\n';").replace('<<",\n";','<<",\\n";'))
text = replace(text, "    matcher.peer_budget=budget;",
                       "    matcher.peer_budget=budget;\n    matcher.experiment_leaf=leaf;")
text = replace(text, "    matcher.inspect_now=testing&&(frame%25==0);",
                       "    matcher.inspect_now=false;")
text = replace(text, "    if(view)branch.stream.flush();", """    if(sampling_fixed.is_open() && matcher.arm=='F' && (!late_fork||frame>=late_fork)
        && closure::shield_frames.count(frame))
      closure::probe("Shield1",frame,scan.last,matcher.high,predicted_pose,*map,native,leaf,sampling_fixed,point_details);
    if(view)branch.stream.flush();""")
text = replace(text, 'score_native,score_g\\n";', 'score_native,score_g,range_valid_raw_returns\\n";')
text = replace(text, "      <<s.score_native<<','<<s.score_g<<'\\n';",
                       "      <<s.score_native<<','<<s.score_g<<','<<scan.returns.size()<<'\\n';")
text = replace(text, '#include "normal_runner.hpp"', '#include "closure_normal.hpp"')
text = replace(text, "      for(const std::string area:", """      std::ofstream fixed(out/"sampling_fixed.csv"), points(out/"point_details.csv");
      closure::setup(fixed,points);
      for(const std::string area:""")
text = replace(text, 'out/(area+".csv"),target,map,native);', 'out/(area+".csv"),target,map,native,area,fixed,points);')
(out / "closure_localizer.cpp").write_text(text)

text = source("docs/m4_surface_ndt/normal_runner.hpp")
text = replace(text, "std::shared_ptr<const bievr::BIEVRMap> map,Native& native) {",
    "std::shared_ptr<const bievr::BIEVRMap> map,Native& native,const std::string& area,\n"
    "            std::ostream& fixed,std::ostream& points) {")
text = replace(text, "  Imu sample;", "  size_t frame=0;\n  Imu sample;")
text = replace(text, "      matcher.high=cloud;", """      if(arm=='A'&&(frame==10||frame==40))
        closure::probe("IILABS_"+area,frame,stamp,cloud,tracker.matrix(),*map,native,.25,fixed,points);
      matcher.high=cloud;""")
text = replace(text, "    apply('G',g,mg);", "    if(++frame>40) break;")
text = replace(text, "  Matcher ma('A',target,map,native,nullptr),mg('G',target,map,native,nullptr);",
                     "  Matcher ma('A',target,map,native,nullptr);")
text = replace(text, "  Registration::Ptr ra(&ma,[](Registration*){}),rg(&mg,[](Registration*){});",
                     "  Registration::Ptr ra(&ma,[](Registration*){});")
text = replace(text, "  Tracker a(ra,pos,q,0.),g(rg,pos,q,0.);", "  Tracker a(ra,pos,q,0.);")
(out / "closure_normal.hpp").write_text(text)
