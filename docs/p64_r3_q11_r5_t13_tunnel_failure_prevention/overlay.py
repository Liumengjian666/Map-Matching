"""Copy and instrument the verified T11 replay without editing any legacy worktree."""
import argparse
from pathlib import Path
import shutil


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f"frozen source anchor count {source.count(old)}: {old[:100]}")
    return source.replace(old, new)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True)
    for name in ("pclomp", "kkl", "hdl_localization"):
        shutil.copytree(args.base / name, args.out / name, dirs_exist_ok=True)
    for path in args.base.glob("*.hpp"):
        shutil.copyfile(path, args.out / path.name)
    shutil.copyfile(args.base / "tracker.cpp", args.out / "tracker.cpp")
    ukf = args.out / "kkl/alg/unscented_kalman_filter.hpp"
    data = ukf.read_text()
    data = replace(data, "      mean = (ext_mean_pred + kalman_gain * innovation).head(N);",
                   "      t13::gain(kalman_gain, innovation, S);\n      mean = (ext_mean_pred + kalman_gain * innovation).head(N);")
    data = replace(data, "    const auto& K = kalman_gain;",
                   "    const auto& K = kalman_gain;\n    t13::gain(kalman_gain, measurement - expected_measurement_mean, expected_measurement_cov);")
    data = replace(data, "    kalman_gain = sigma * expected_measurement_cov.inverse();",
                   "    t13::inflate(expected_measurement_cov, measurement - expected_measurement_mean);\n    kalman_gain = sigma * expected_measurement_cov.inverse();")
    ukf.write_text(data)
    causal = (args.base / "causal.cpp").read_text()
    causal = replace(causal, '    need(fs::create_directory(out),"output already exists");', '''    need(fs::create_directory(out),"output already exists");
    const auto anchor_sec = t10::option("T13_FORK_SECONDS", "-1");
    const auto fork_mode = t10::option("T13_FORK_MODE", "NONE");
    const double fork_seconds = std::stod(anchor_sec);
    const bool protect = t10::option("T13_POLICY","A")=="P";
    auto protection_log=file(out/"protection.csv","frame,stamp_ns,noise_inflation_m2,axis_x,axis_y,axis_z,predicted_axis_step");

    std::uint64_t first_scan = 0;
    if(t10::option("T13_TRACE","0")=="1"){
      t13::trace.open(out/"gain.csv");
      t13::trace << std::setprecision(17) << "frame,gain,innovation,innovation_cov\\n";
    }''')
    causal = replace(causal, '      const auto prev_ns=last_scan;', '''      t13::frame=frame;
      t13::protection={};
      if(!first_scan)first_scan=ns;
      const bool forked = fork_seconds >= 0 && double(ns-first_scan)*1e-9 >= fork_seconds;
      const auto prev_ns=last_scan;''')
    causal = replace(causal, '      tracker.correct(stamp,scan);', '''      if(forked && fork_mode=="IMU"){
        actual="PROPAGATE";
      }else{
        if(forked && fork_mode=="SHADOW"){
          const auto normal_hook=tracker.decision_hook;
          tracker.decision_hook=[&](const Pose& initial, Pose& update){
            if(normal_hook)normal_hook(initial,update);
            actual="PROPAGATE";
            return false;
          };
        }
        tracker.correct(stamp,scan);
      }''')
    causal = replace(causal, '      const auto predicted=tracker.logged_mean();', '''      if(protect){
        const auto normal_hook=tracker.decision_hook;
        tracker.decision_hook=[&,normal_hook](const Pose& initial,Pose& update){
          if(normal_hook && !normal_hook(initial,update))return false;
          const auto shape=t10::native_spectrum();
          if(actual!="NATIVE" || !shape.valid || !converged || shape.eigen[1]<=0. ||
             shape.eigen[0]>.5*shape.eigen[1] || !prev_ns || ns-prev_ns>150000000) return true;
          const auto axis=shape.axis.cast<float>().eval();
          const auto step=axis.dot(initial.block<3,1>(0,3)-previous.head<3>());
          const auto speed=axis.dot(tracker.vel());
          const auto variance=axis.dot(cov_before.block<3,3>(3,3)*axis);
          if(std::abs(step)>1e-6f && step*speed>0.f && speed*speed>std::max(0.f,variance)){
            t13::protection.axis=axis;
            t13::protection.step=step;
          }
          return true;
        };
      }
      const auto predicted=tracker.logged_mean();''')
    causal = replace(causal, '      const auto updates=tracker.map_updates-before;', '''      if(protect)protection_log<<frame<<','<<ns<<','<<t13::protection.inflation
        <<','<<t13::protection.axis.x()<<','<<t13::protection.axis.y()<<','<<t13::protection.axis.z()
        <<','<<t13::protection.step<<'\\n';
      const auto updates=tracker.map_updates-before;''')
    (args.out / "causal.cpp").write_text(causal)


if __name__ == "__main__":
    main()
