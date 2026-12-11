#!/usr/bin/env python3
"""Attach fixed-state CDMA probes to the frozen causal replay."""
from pathlib import Path

def replace(text,before,after):
    if text.count(before)!=1:
        raise ValueError(before)
    return text.replace(before,after,1)

p=Path("run/closure_localizer.cpp")
s=p.read_text()
s=replace(s,'#include "diagnostics.hpp"','#include "diagnostics.hpp"\n#include "shadow.hpp"')
s=replace(s,'    if(std::getenv("M3_FIXED_PROBES")){','''    if(const char* attr=std::getenv("CDMA_ATTRIBUTES"))
      cdma_probe=std::make_unique<cdma::Probe>(out,attr);
    if(std::getenv("M3_FIXED_PROBES")){''')
s=replace(s,'  std::ofstream sampling_fixed,point_details;','  std::ofstream sampling_fixed,point_details;\n  std::unique_ptr<cdma::Probe> cdma_probe;')
s=replace(s,"    if(view)branch.stream.flush();",'''    if(cdma_probe && matcher.arm=='F' && closure::shield_frames.count(frame))
      cdma_probe->run("Shield1",frame,scan.last,matcher.high,predicted_pose,*map,native,target);
    if(view)branch.stream.flush();''')
s=replace(s,'    if(argc==6 && std::string(argv[1])=="iilabs"){','''    if(argc==6 && std::string(argv[1])=="build_shield"){
      auto map=loadBump(argv[2],argv[3]);
      std::filesystem::create_directories(argv[5]);
      cdma::build(*map,argv[4],argv[5],true);
      return 0;
    }
    if(argc==4 && std::string(argv[1])=="build_iilabs"){
      const std::filesystem::path out=argv[3];
      std::filesystem::create_directories(out);
      std::ofstream receipt(out/"map_receipt.csv");
      auto map=normal_regression::prepare(argv[2],receipt);
      cdma::build(*map,argv[2],argv[3],false);
      return 0;
    }
    if(argc==6 && std::string(argv[1])=="iilabs"){''')
s=replace(s,'      for(const std::string area:', '''      const char* attributes=std::getenv("CDMA_ATTRIBUTES");
      if(!attributes) throw std::runtime_error("Missing IILABS CDMA table path");
      cdma::Probe probe(out.string(),attributes);
      for(const std::string area:''')
s=replace(s,'target,map,native,area,fixed,points);','target,map,native,area,probe);')
p.write_text(s)

p=Path("run/closure_normal.hpp")
s=p.read_text()
s=replace(s,'std::ostream& fixed,std::ostream& points','cdma::Probe& probe')
s=replace(s,'closure::probe("IILABS_"+area,frame,stamp,cloud,tracker.matrix(),*map,native,.25,fixed,points);',
          'probe.run("IILABS_"+area,frame,stamp,cloud,tracker.matrix(),*map,native,target);')
p.write_text(s)
