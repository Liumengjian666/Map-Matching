#!/usr/bin/env python3
"""Compile an independent overlay from the already verified R1 build."""
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

source, out = (Path(p).resolve() for p in sys.argv[1:])
here = Path(__file__).resolve().parent
out.mkdir(parents=True, exist_ok=True)
for rel in ("tracker.cpp","pclomp","kkl","hdl_localization","bias_fine.hpp","fine_online.hpp",
            "range_geometry.hpp","recovery.hpp","strong_ndt.hpp","gicp.o"):
    src=source/rel
    if src.is_dir():
        shutil.copytree(src,out/rel,dirs_exist_ok=True)
    else:
        shutil.copy2(src,out/rel)


def once(value,old,new):
    if value.count(old)!=1:
        raise RuntimeError(f"frozen R1 source changed: {old}")
    return value.replace(old,new)


header=out/"hdl_localization/pose_estimator.hpp"
header.write_text(once(header.read_text(),"  Eigen::MatrixXf covariance() const;",
    """  std::unique_ptr<PoseEstimator> r2_fork(pcl::Registration<PointT,PointT>::Ptr& matcher) const;
  Eigen::MatrixXf covariance() const;"""))
tracker=out/"tracker.cpp"
tracker.write_text(once(tracker.read_text(),"PoseEstimator::~PoseEstimator() {}",
    """PoseEstimator::~PoseEstimator() {}

std::unique_ptr<PoseEstimator> PoseEstimator::r2_fork(pcl::Registration<PointT,PointT>::Ptr& matcher) const {
  if (odom_ukf || direction_action!='N' || research_guess_shift.norm()!=0.f)
    throw std::logic_error("R2 audit requires the native filter path");
  auto fork=std::make_unique<PoseEstimator>(matcher,pos(),quat(),cool_time_duration);
  fork->ukf=std::make_unique<kkl::alg::UnscentedKalmanFilterX<float,PoseSystem>>(*ukf);
  fork->init_stamp=init_stamp;
  fork->prev_stamp=prev_stamp;
  fork->last_correction_stamp=last_correction_stamp;
  fork->process_noise=process_noise;
  fork->last_observation=last_observation;
  fork->wo_pred_error=wo_pred_error;
  fork->imu_pred_error=imu_pred_error;
  fork->odom_pred_error=odom_pred_error;
  fork->map_updates=map_updates;
  return fork;
}"""))
cpp=(source/"causal.cpp").read_text()
cpp=once(cpp,'#include "fixed.hpp"','#include "fixed.hpp"\n#include "r2_common.hpp"')
cpp=once(cpp,'    InstrumentedScorer searcher(target);','''    const bool r2_audit=t10::option("R2_AUDIT","0")=="1";
    std::vector<r2::Forecast> forks;
    pcl::Registration<Point,Point>::Ptr audit_registration;
    r2::AuditMatcher* audit_matcher=nullptr;
    std::ofstream branch,fidelity,association,forecast;
    if(r2_audit) {
      need(mode=="T5_A" && m1_method=="OFF","audit requires frozen M0");
      audit_matcher=new r2::AuditMatcher(target);
      audit_registration.reset(audit_matcher);
      branch.open(out/"branch.csv"); fidelity.open(out/"fidelity.csv"); association.open(out/"association.csv");
      forecast.open(out/"forecast.csv");
      branch<<std::setprecision(15)<<"frame,stamp_ns,method,input,selected,iterations,converged,worst,weak_raw,selection_ms,align_ms,selection_queries,terminal_delta_m,terminal_angle_deg,terminal_weak_delta_m,seed,terminal,prior,prior_covariance,posterior,correction\\n";
      fidelity<<std::setprecision(15)<<"frame,method,path,u,full_reward,subset_reward,reward_error,weak_gradient_error,gradient_error_norm,full_exact_weak_curvature,subset_psd_weak_curvature,implied_weak_step_error_m,exact_hessian_difference_norm,exact_cost_hessian,psd_proxy,native_reward_gradient,weak_axis,scaled_psd_eigenaxis,full_optimizer_chord\\n";
      association<<std::setprecision(12)<<"frame,method,path,u,full_n,selected_n,full_changed,selected_changed,full_changed_fraction,selected_changed_fraction\\n";
      forecast<<std::setprecision(15)<<"origin,target_frame,method,mean,covariance\\n";
    }
    InstrumentedScorer searcher(target);''')
cpp=once(cpp,'        { t8p::Phase phase(t8p::Predict); tracker.predict(t,acc,gyro); } last_imu=imu_ns; ++imu_n;has_imu=read_imu();',
    '''        { t8p::Phase phase(t8p::Predict); tracker.predict(t,acc,gyro); }
        for(auto& fork:forks) fork.tracker->predict(t,acc,gyro);
        last_imu=imu_ns; ++imu_n;has_imu=read_imu();''')
cpp=once(cpp,'      const auto predicted=tracker.logged_mean();',
    '''      const auto predicted=tracker.logged_mean();
      for(auto& fork:forks){
        forecast<<fork.origin<<','<<frame<<','<<fork.method<<',';
        list(forecast,fork.tracker->logged_mean());forecast<<',';
        list(forecast,fork.tracker->covariance());forecast<<'\\n';
      }
      forks.clear();
      if(r2_audit && r2::auditFrame(frame))
        r2::diagnostics(frame,stamp,tracker,*audit_matcher,audit_registration,scan,branch,fidelity,association,forks);''')
overlay=here/"r2_overlay.py"
if overlay.is_file():
    namespace={}
    exec(compile(overlay.read_text(),str(overlay),"exec"),namespace)
    cpp=namespace["modify"](cpp,once)
(out/"causal.cpp").write_text(cpp)
compiler=(source/"compiler.sh").read_text().replace(' -I"$out"', ' -I"$out" -I'+shlex.quote(str(here)),1)
if (out/"tracker.o").is_file():
    compiler="\n".join(x for x in compiler.splitlines() if ' -c "$out/tracker.cpp"' not in x)+"\n"
compiler="\n".join(x for x in compiler.splitlines() if ' -c "$d/gicp.cpp"' not in x)+"\n"
(out/"compiler.sh").write_text(compiler)
subprocess.run(["bash",str(out/"compiler.sh"),str(out)],check=True)
