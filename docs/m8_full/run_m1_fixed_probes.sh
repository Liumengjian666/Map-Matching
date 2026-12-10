#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
fixture=$(realpath "${1:?fixture TSV required}")
output=$(realpath -m "${2:?output directory required}")
probe="$PWD/run/m1_fixed_probe"
mkdir -p "$probe"
cp run/build/causal.cpp "$probe/causal.cpp"
cp docs/m1_r1_information_preserving_ndt/fixed.hpp "$probe/fixed.hpp"
/usr/bin/python3 - "$probe/fixed.hpp" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
code = path.read_text()
old = '''    Eigen::Vector3f axis;
    need(bool(fixture>>axis.x()>>axis.y()>>axis.z()),"missing profile axis");
    axis.normalize();
    if(active_map!=map_path){ solver=std::make_unique<Matcher>(load(map_path)); active_map=map_path; }
    auto& matching=*solver;
    auto source=downsample(load(scan_path));
    const auto raw_moments=matching.moments(*source,center);'''
new = '''    std::string axis_mode;
    need(bool(fixture>>axis_mode),"missing profile axis mode");
    if(active_map!=map_path){ solver=std::make_unique<Matcher>(load(map_path)); active_map=map_path; }
    auto& matching=*solver;
    auto source=downsample(load(scan_path));
    Eigen::Vector3f axis;
    if(axis_mode=="AUTO_NATIVE") {
      Vector axis_gradient; Matrix axis_hessian;
      const Cloud::ConstPtr immutable_source=source;
      matching.nativeDerivatives(immutable_source,center,axis_gradient,axis_hessian);
      const Eigen::Matrix3d translation_hessian=axis_hessian.topLeftCorner<3,3>();
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axis_solver(
        .5*(translation_hessian+translation_hessian.transpose()));
      need(axis_solver.info()==Eigen::Success,"native translation Hessian eigensolve failed");
      axis=axis_solver.eigenvectors().col(0).cast<float>();
    } else {
      std::istringstream first(axis_mode);
      need(bool(first>>axis.x()>>std::ws)&&first.eof()&&bool(fixture>>axis.y()>>axis.z()),"invalid explicit profile axis");
    }
    need(axis.allFinite()&&axis.norm()>1e-8f,"invalid native profile axis");
    axis.normalize();
    axes<<name<<','<<axis.x()<<','<<axis.y()<<','<<axis.z()<<'\\n';
    const auto raw_moments=matching.moments(*source,center);'''
if code.count(old) != 1:
    raise SystemExit("fixed.hpp source block changed; refusing to patch")
code = code.replace(old, new)
old2 = '''  std::ofstream stats(output/"fixed.csv"), curve(output/"curves.csv"), points(output/"points.csv");'''
new2 = '''  std::ofstream stats(output/"fixed.csv"), curve(output/"curves.csv"), points(output/"points.csv"), axes(output/"axes.csv");
  axes<<"frame,axis_x,axis_y,axis_z\\n";'''
if code.count(old2) != 1:
    raise SystemExit("fixed.hpp output block changed; refusing to patch")
code = code.replace(old2,new2)
path.write_text(code)
PY
export root="$PWD"
export m8_frozen=/home/jian/m1_r1_ws/run/m1-build
export authors=/home/jian/m8_rms_upstream
bash /home/jian/m8_final_ws/run/compile.sh "$probe"
LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 \
  "$probe/causal" m1-fixed "$fixture" "$output"
