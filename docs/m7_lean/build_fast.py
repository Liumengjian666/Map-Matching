#!/usr/bin/env python3
"""Build the one-method NDT override against the frozen runtime headers."""
import hashlib
from pathlib import Path
import shutil
import subprocess

root=Path(__file__).resolve().parents[2]
runtime=Path('/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime')
source=runtime/'src/ndt_omp/include/pclomp'
build=root/'run/ndt_fast'
build.mkdir(parents=True,exist_ok=True)
for name in ('ndt_omp.h','voxel_grid_covariance_omp.h'):
    shutil.copy2(source/name,build/name)
original=(source/'ndt_omp_impl.hpp').read_text()
statement='\t\t\tcomputePointDerivatives(x, point_gradient_, point_hessian_);\n'
point='\t\t\tx_pt = input_->points[idx];\n\t\t\tx = Eigen::Vector3d(x_pt.x, x_pt.y, x_pt.z);\n'
loop='\t\tfor (typename std::vector<TargetGridLeafConstPtr>::iterator neighborhood_it = neighborhood.begin(); neighborhood_it != neighborhood.end(); neighborhood_it++)'
start=original.index('::computeDerivatives(')
end=original.index('::computeAngleDerivatives(',start)
section=original[start:end]
if section.count(statement)!=1 or section.count(point)!=1 or section.count(loop)!=1:
    raise RuntimeError('Expected frozen NDT derivative loop')
patched=section.replace(statement,'',1).replace(point,'',1).replace(loop,
    '\t\t// The point derivative depends on source point and trial pose, not the target leaf.\n'
    '\t\tif (!neighborhood.empty()) {\n'+point+statement+'\t\t}\n\n'+loop,1)
(build/'ndt_omp_impl.hpp').write_text(original[:start]+patched+original[end:])
(build/'ndt_fast.cpp').write_text('''#include <pcl/point_types.h>
#include "ndt_omp_impl.hpp"
template double pclomp::NormalDistributionsTransform<pcl::PointXYZI,pcl::PointXYZI>::computeDerivatives(
    Eigen::Matrix<double,6,1>&,Eigen::Matrix<double,6,6>&,pcl::PointCloud<pcl::PointXYZI>&,
    Eigen::Matrix<double,6,1>&,bool);
''')
subprocess.run(['g++','-std=c++17','-O3','-DNDEBUG','-fPIC','-shared','-fopenmp','-I/usr/include/eigen3',
    '-I/usr/include/pcl-1.10',str(build/'ndt_fast.cpp'),f'-L{runtime}/devel/lib',
    f'-Wl,-rpath,{runtime}/devel/lib','-Wl,-z,defs','-lndt_omp','-lpcl_registration','-lpcl_kdtree','-lpcl_common',
    '-o',str(build/'libndt_fast.so')],check=True)
for data in (source/'ndt_omp_impl.hpp',runtime/'devel/lib/libndt_omp.so',build/'libndt_fast.so'):
    print(hashlib.sha256(data.read_bytes()).hexdigest(),data.name)
