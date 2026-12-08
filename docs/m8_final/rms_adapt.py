"""Expose upstream RMS's sampling core for the same NDT cloud input."""
import sys
from pathlib import Path

src,out=map(Path,sys.argv[1:])
out.mkdir(parents=True,exist_ok=True)
header=(src/'include/rms/rms.h').read_text()
header=header[header.index('namespace rms'):]
header=header.replace('RMS(mrs_lib::ParamLoader& param_loader);\n  void sample(sensor_msgs::PointCloud2::Ptr& msg_inout);',
'''explicit RMS(float lambda) : _lambda(lambda), _voxel_input(.15f), _voxel_output(.15f) {}
  t_indices select(const t_points& points);
  float calibrate(const t_points& points);''')
start=header.index('  // | --------------- ROS')
stop=header.index('  // | ---------------- RMS',start)
header=header[:start]+'private:\n'+header[stop:]
(out/'rms.hpp').write_text('''#pragma once
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <rms/histogram.h>
'''+header)
code=(src/'src/rms.cpp').read_text()
def intact(name):
    begin=code.index('/*//{ '+name+' */')
    return code[begin:code.index('/*//}*/',begin)+7]
parts=[intact(s) for s in ['sampleByGFH()','computeGFH()','voxelizeIndices()']]
parts[1]=parts[1].replace('boost::make_shared<pcl::Indices>()','pcl::IndicesPtr(new pcl::Indices())')
(out/'rms.cpp').write_text('''#include "rms.hpp"
#include <tsl/robin_map.h>
#include <numeric>
namespace rms {
t_indices RMS::select(const t_points& points) {
  t_indices ids(points->size());
  std::iota(ids.begin(),ids.end(),0);
  voxelizeIndices(_voxel_input,points,ids,true);
  return sampleByGFH(points,computeGFH(points,ids),_K,_lambda);
}
float RMS::calibrate(const t_points& points) {
  t_indices ids(points->size());
  std::iota(ids.begin(),ids.end(),0);
  voxelizeIndices(_voxel_input,points,ids,true);
  const auto gfh=computeGFH(points,ids);
  if(ids.size()<points->size()/2 || points->size()<2*_K) return 0.000001f;
  Histogram1D hist(_K,0.f,1.f,gfh);
  float max_rate=0.f,entropy=0.f;
  for(size_t n=1;n<=points->size()/2;++n){
    hist.selectByUniformnessMaximization(entropy);
    if(n<=_K)max_rate=std::max(max_rate,entropy/n);
  }
  return max_rate>0 ? entropy/(points->size()/2*max_rate) : .004f;
}
'''+'\n'.join(parts)+'\n}\n')
(out/'LICENSE').write_bytes((src/'LICENSE').read_bytes())
