#!/usr/bin/env python3
"""Generate a separate instrumented optimizer from the frozen author algorithms."""
from pathlib import Path
import hashlib
import subprocess

rev="ccb78282786c3e191e7bb8a8069f751b42ef759e"
repo="/home/jian/shield1_mechanism_ws/run/BIEVR"
root=Path("run")
root.mkdir(exist_ok=True)

def author(path):
    return subprocess.check_output(["git","-C",repo,"show",f"{rev}:{path}"],text=True)

def replace(s,a,b):
    if s.count(a)!=1:
        raise ValueError(a)
    return s.replace(a,b,1)

hdr=author("BIEVR/include/bievr_lio/ls_optimizer.h")
src=author("BIEVR/src/ls_optimizer.cpp")
sample=hdr.split("inline bool sampleValueAndGradient",1)[1].split("\nstruct Accumulator",1)[0]
sample="inline bool observedSample"+sample
sample=replace(sample,"double& dIdx, double& dIdy)","double& dIdx, double& dIdy, SupportCounts& support)")
sample=replace(sample,"if (x0 < 0 || y0 < 0 || x1 > max_x || y1 > max_y) return false;",
    "if (x0 < 0 || y0 < 0 || x1 > max_x || y1 > max_y) {++support.out_of_pixels; return false;}")
sample=replace(sample,"if (ws == 0.0) return false;","if (ws == 0.0) {++support.empty_mask; return false;}")
sample=replace(sample,"dIdx = 0.0;\n  dIdy = 0.0;","dIdx = 0.0;\n  dIdy = 0.0;\n  bool supported_u=false,supported_v=false;")
sample=replace(sample,"dIdx = 0.5 * (vp - vm);","dIdx = 0.5 * (vp - vm);\n      supported_u=true;")
sample=replace(sample,"dIdy = 0.5 * (vp - vm);","dIdy = 0.5 * (vp - vm);\n      supported_v=true;")
sample=replace(sample,"  return true;","  support.missing_u+=!supported_u;\n  support.missing_v+=!supported_v;\n  return true;")
cls=hdr.split("class LsqRegistration {",1)[1].split("}  // namespace bievr",1)[0]
cls="class ObservedRegistration {"+cls.replace("LsqRegistration","ObservedRegistration")
cls=replace(cls,"  Transform computeTransformation", "  MatchTrace* trace=nullptr;\n  Transform computeTransformation")
(root/"observed_optimizer.hpp").write_text('#pragma once\n#include "trace.hpp"\nnamespace bievr {\n'+sample+cls+'}\n')

s=src.replace('#include "bievr_lio/ls_optimizer.h"','#include "observed_optimizer.hpp"').replace("LsqRegistration","ObservedRegistration")
# The frozen instrumented M3 library initializes this matrix to zero for its no-image ablation.
s=replace(s,"Eigen::Matrix<double, 1, 2> I_Jac;","Eigen::Matrix<double, 1, 2> I_Jac = Eigen::Matrix<double, 1, 2>::Zero();")
s=replace(s,"  Transform x0 = T_W_L_init;",'''  if(!trace || config_.max_iterations>20 || config_.lm_max_iterations>20)
    throw std::runtime_error("Unsupported observer configuration");
  trace->reset();
  trace->map=&map_;
  Transform x0 = T_W_L_init;''')
# Retain the author cost-only reduction verbatim. It is used for LM trials.
loc=s.index("  Accumulator identity_accumulator;")
end=s.index("\nnamespace {",loc)
original=s[loc:end]
on=original.replace("Accumulator","ObservedAccumulator")
on=replace(on,"if (!map_.nearestVoxel(p_W, hash)) continue;","if (!map_.nearestVoxel(p_W, hash)) {++local_acc.support.no_chart; continue;}")
on=replace(on,"if (!voxel) continue;","if (!voxel) {++local_acc.support.no_chart; continue;}\n            ++local_acc.support.nearest;")
on=replace(on,"if (!sampleValueAndGradient(voxel, x, y, I, dIdx, dIdy)) continue;",
    "if (!observedSample(voxel, x, y, I, dIdx, dIdy, local_acc.support)) continue;")
on=replace(on,"          local_acc.add(r, &J);",'''          local_acc.add(r, &J);
          if(i%2==0){
            const double w=std::abs(r)<=config_.huber_delta?1.:config_.huber_delta/std::abs(r);
            local_acc.group_a.noalias()+=(w*J.transpose())*J;
            ++local_acc.a_count;
          }''')
on=replace(on,"    num_effective_points_ = total.count;",'''    num_effective_points_ = total.count;
    auto& entry=trace->iterations[trace->size++];
    entry.pose=T_W_L;
    entry.H=*H;
    entry.b=*b;
    entry.group_a=total.group_a;
    entry.support=total.support;
    entry.count=total.count;
    entry.a_count=total.a_count;
    entry.attempts=0;''')
s=s[:loc]+"  if(compute_jacobians){\n"+on.rsplit("}",1)[0]+"  }\n"+original+s[end:]
s=replace(s,"  double y0 = linearize(x0, &H, &b);","  double y0 = linearize(x0, &H, &b);\n  auto& entry=trace->iterations[trace->size-1];")
s=replace(s,"    if (rho < 0) {","    entry.trials[entry.attempts++]=rho<0?'R':(std::isfinite(rho)?'A':'N');\n    if (rho < 0) {")
(root/"observed_optimizer.cpp").write_text(s)
