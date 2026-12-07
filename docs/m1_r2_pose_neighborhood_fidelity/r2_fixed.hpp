#pragma once

namespace r2 {
inline int fixed(const fs::path& input,const fs::path& output) {
  fs::create_directories(output);
  std::ifstream fixture(input);
  std::ofstream result(output/"fixed.csv"), profile(output/"profile.csv");
  result<<std::setprecision(15)<<"frame,method,n,k,iterations,converged,worst,weak_raw,queries,selection_ms,align_ms,status,probe_radius,probe_risk,terminal_delta_m,terminal_angle_deg,weak_terminal_delta_m,probe_reward_gap,probe_gap_error\n";
  profile<<std::setprecision(15)<<"frame,method,path,u,full_reward,subset_reward,full_weak_gradient,subset_weak_gradient,full_exact_curvature,subset_exact_curvature,exact_hessian_error,full_changed_fraction,retained_changed_fraction\n";
  std::string name,map_path,scan_path,loaded;
  std::unique_ptr<Matcher> matcher;
  std::unique_ptr<AuditMatcher> assoc;
  while(fixture>>name>>map_path>>scan_path) {
    const Pose center=readPose(fixture);
    Eigen::Vector3f unused;
    need(bool(fixture>>unused.x()>>unused.y()>>unused.z()),"missing fixture metadata");
    if(loaded!=map_path) {
      const auto target=load(map_path);
      matcher=std::make_unique<Matcher>(target);
      assoc=std::make_unique<AuditMatcher>(target);
      loaded=map_path;
    }
    auto source=downsample(load(scan_path));
    const auto n=source->size();
    const auto seeds=assoc->leaves(*source,center);
    struct Evaluation { m1::Selection points; std::string method,status; double radius,risk,change,error; Pose terminal; };
    std::vector<Evaluation> arms;
    Pose full_end=center;
    Eigen::Vector3f physical=Eigen::Vector3f::UnitX();
    for(const std::string method:{"FULL","RANDOM","VOXEL","M1","R2_FIXED","R2_ADAPT"}) {
      m1::Selection points;
      Selection preview;
      if(method=="R2_FIXED"||method=="R2_ADAPT") {
        preview=select(*matcher,source,center,method=="R2_ADAPT");
        points=std::move(preview.scan);
      } else {
        points=m1::select(*matcher,source,center,method,method=="FULL"?1.:.5,7,false);
        preview.status="REFERENCE";
      }
      if(method=="FULL") physical=longitudinal(points.full,center);
      const auto k=points.selected->size();
      const auto begin=Clock::now();
      Cloud aligned;
      matcher->setInputSource(points.selected);
      matcher->align(aligned,center);
      const double align_ms=1000*elapsed(begin);
      const Pose pose=matcher->getFinalTransformation();
      if(method=="FULL") full_end=pose;
      const auto delta=tangent(full_end,pose);
      result<<name<<','<<method<<','<<n<<','<<k<<','<<matcher->getFinalNumIteration()<<','<<matcher->hasConverged()
            <<','<<points.worst<<','<<points.weak<<','<<points.queries<<','<<points.selection_ms<<','<<align_ms
            <<','<<preview.status<<','<<preview.radius<<','<<preview.risk_m<<','<<delta.head<3>().norm()
            <<','<<delta.tail<3>().norm()*deg/5.<<','<<physical.dot(pose.topRightCorner<3,1>()-full_end.topRightCorner<3,1>())
            <<','<<preview.score_gap<<','<<preview.error_difference<<'\n';
      arms.push_back({std::move(points),method,preview.status,preview.radius,preview.risk_m,preview.score_gap,
                      preview.error_difference,pose});
    }
    for(const std::string path:{"WEAK_TRANSLATION","OPTIMIZER_CHORD"}) {
      const auto slots=path=="WEAK_TRANSLATION"?std::vector<double>{-.20,-.10,-.05,0.,.05,.10,.20}:
                                               std::vector<double>{0.,.5,1.};
      for(double u:slots) {
        Pose trial=center;
        if(path=="WEAK_TRANSLATION") trial.topRightCorner<3,1>()+=float(u)*physical;
        else {
          trial.topRightCorner<3,1>()+=float(u)*(full_end.topRightCorner<3,1>()-center.topRightCorner<3,1>());
          trial.topLeftCorner<3,3>()=Eigen::Quaternionf(center.topLeftCorner<3,3>()).slerp(float(u),Eigen::Quaternionf(full_end.topLeftCorner<3,3>())).toRotationMatrix();
        }
        const Eigen::Vector3d axis=physical.cast<double>();
        m1::Matrix H;
        m1::Vector G;
        const double reward=matcher->nativeDerivatives(source,trial,G,H)/n;
        const auto leaves=assoc->leaves(*source,trial);
        std::vector<bool> changes(n);
        std::size_t change_all=0;
        for(std::size_t idx=0;idx<n;++idx) {
          changes[idx]=leaves[idx]!=seeds[idx];
          change_all+=changes[idx];
        }
        for(const auto& arm:arms) {
          const auto k=arm.points.selected->size();
          m1::Matrix Hs;
          m1::Vector Gs;
          const double subset=matcher->nativeDerivatives(arm.points.selected,trial,Gs,Hs)/k;
          std::size_t change_subset=0;
          if(k==n) change_subset=change_all;
          else for(int idx:arm.points.retained) change_subset+=changes[idx];
          profile<<name<<','<<arm.method<<','<<path<<','<<u<<','<<reward<<','<<subset
                 <<','<<axis.dot(G.head<3>())/n<<','<<axis.dot(Gs.head<3>())/k
                 <<','<<-axis.dot(H.topLeftCorner<3,3>()*axis)/n
                 <<','<<-axis.dot(Hs.topLeftCorner<3,3>()*axis)/k
                 <<','<<(H/n-Hs/k).norm()<<','<<double(change_all)/n<<','<<double(change_subset)/k<<'\n';
        }
      }
    }
    result.flush();profile.flush();
  }
  need(fixture.eof()&&!loaded.empty(),"invalid R2 fixture");
  return 0;
}
} // namespace r2
