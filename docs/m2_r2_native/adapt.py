#!/usr/bin/env python3
from pathlib import Path

def replace(text,before,after):
    if text.count(before)!=1:
        raise ValueError(before)
    return text.replace(before,after,1)

p=Path("run/closure_localizer.cpp")
s=p.read_text()
s=replace(s,'#include "diagnostics.hpp"','#include "diagnostics.hpp"\n#include "support_probe.hpp"')
s=replace(s,"  double experiment_leaf=.25;",'''  double experiment_leaf=.25;
  m2native::Session* live_trace=nullptr;
  uint64_t trace_stamp=0;''')
s=replace(s,"    bievr::Pointcloud chosen;","    if(live_trace) live_trace->begin(frame_number,trace_stamp,seed);\n    bievr::Pointcloud chosen;")
s=replace(s,'''      bievr::LsqRegistration solve(*map,chosen,config);
      const auto fit=solve.computeTransformation(seed);
      final_transformation_=fit.matrix().cast<float>();
      stats.effective=solve.numEffectivePoints();''','''      if(live_trace){
        bievr::ObservedRegistration solve(*map,chosen,config);
        solve.trace=&live_trace->trace;
        const auto fit=solve.computeTransformation(seed);
        live_trace->frame.fitted=fit;
        final_transformation_=fit.matrix().cast<float>();
        stats.effective=solve.numEffectivePoints();
      }else{
        bievr::LsqRegistration solve(*map,chosen,config);
        const auto fit=solve.computeTransformation(seed);
        final_transformation_=fit.matrix().cast<float>();
        stats.effective=solve.numEffectivePoints();
      }''')
s=replace(s,'    diagnostic=false;','''    diagnostic=false;
    if(std::getenv("M2_NATIVE_ON"))live_trace=std::make_unique<m2native::Session>(out+"/shield");
    if(std::getenv("M2_SUPPORT_AUDIT"))support=std::make_unique<m2native::SupportProbe>(out+"/support.csv");''')
s=replace(s,"  size_t late_fork=0;",'''  size_t late_fork=0;
  std::unique_ptr<m2native::Session> live_trace;
  std::unique_ptr<m2native::SupportProbe> support;''')
s=replace(s,"    matcher.frame_number=frame;","""    matcher.frame_number=frame;
    matcher.trace_stamp=scan.last;
    matcher.live_trace=(testing && (frame<200||frame>=2523))?live_trace.get():nullptr;""")
s=replace(s,"    const double core=elapsedMs(begin);","""    const auto end_direction=Clock::now();
    if(matcher.live_trace)
      live_trace->finish(live_trace->frame.fitted,matcher.stats.selected,count==1);
    const double direction_ms=matcher.live_trace?elapsedMs(end_direction):0.;
    const double core=elapsedMs(begin);""")
s=replace(s,'score_native,score_g,range_valid_raw_returns\\n";',
    'score_native,score_g,range_valid_raw_returns,selected_xyz_hash,observation_decision,direction_ms\\n";')
s=replace(s,"<<s.score_native<<','<<s.score_g<<','<<scan.returns.size()<<'\\n';",
    """<<s.score_native<<','<<s.score_g<<','<<scan.returns.size()<<','
      <<m2native::hashPoints(matcher.fine_points,matcher.coarse_points)<<','<<matcher.observations<<','<<direction_ms<<'\\n';
    if(matcher.live_trace){
      live_trace->write();
      static const std::set<size_t> audit_frames{75,2524,2548,2557,2580,2605};
      if(support && audit_frames.count(frame))
        support->run(*live_trace,matcher.high,matcher.fine_points+matcher.coarse_points);
    }""")
s=replace(s,'      std::ofstream fixed(out/"sampling_fixed.csv"), points(out/"point_details.csv");\n      closure::setup(fixed,points);','')
s=replace(s,'target,map,native,area,fixed,points);','target,map,native);')
p.write_text(s)

p=Path("run/closure_normal.hpp")
s=p.read_text()
s=replace(s,"map,Native& native,const std::string& area,\n            std::ostream& fixed,std::ostream& points)","map,Native& native)")
s=replace(s,"Matcher ma('A',","Matcher ma('F',")
s=replace(s,'  size_t frame=0;', '''  size_t frame=0;
  std::unique_ptr<m2native::Session> trace;
  if(std::getenv("M2_NATIVE_ON"))trace=std::make_unique<m2native::Session>(out.string());
  ma.live_trace=trace.get();''')
s=replace(s,"      if(arm=='A'&&(frame==10||frame==40))\n        closure::probe(\"IILABS_\"+area,frame,stamp,cloud,tracker.matrix(),*map,native,.25,fixed,points);","")
s=replace(s,"      matcher.high=cloud;","      matcher.high=cloud;\n      matcher.frame_number=frame;\n      matcher.trace_stamp=stamp;")
s=replace(s,"      const auto p=tracker.pos();","""      const auto direction_start=Clock::now();
      const auto corrections=tracker.map_updates-before;
      if(trace)trace->finish(trace->frame.fitted,matcher.stats.selected,corrections==1);
      const double direction_ms=trace?elapsedMs(direction_start):0.;
      const double core=elapsedMs(begin)+common;
      const auto p=tracker.pos();""")
s=replace(s,"input,selected,replaced,corrections,core_ms,select_ms,match_ms\\n",
    "input,selected,effective,corrections,core_ms,select_ms,match_ms,selected_xyz_hash,observation_decision,direction_ms,frame\\n")
s=replace(s,"<<s.input<<','<<s.selected<<','<<s.replaces_final<<','<<tracker.map_updates-before<<','",
    "<<s.input<<','<<s.selected<<','<<s.effective<<','<<corrections<<','")
s=replace(s,"<<elapsedMs(begin)+common<<','<<s.select_ms<<','<<s.match_ms<<'\\n';",
    """<<core<<','<<s.select_ms<<','<<s.match_ms<<','<<m2native::hashPoints(matcher.fine_points,matcher.coarse_points)<<','
            <<matcher.observations<<','<<direction_ms<<','<<frame<<'\\n';
      if(trace)trace->write();""")
s=replace(s,"    apply('A',a,ma);\n    if(++frame>40) break;","    apply('F',a,ma);\n    ++frame;")
p.write_text(s)
