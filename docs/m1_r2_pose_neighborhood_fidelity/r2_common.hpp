#pragma once

namespace r2 {
inline constexpr std::array<int,12> audit_frames={221,222,249,257,329,346,361,373,586,815,838,839};

inline bool auditFrame(int frame) {
  return std::binary_search(audit_frames.begin(),audit_frames.end(),frame);
}

using Tracker=hdl_localization::PoseEstimator;

struct Forecast {
  int origin;
  std::string method;
  std::unique_ptr<Tracker> tracker;
};

class AuditMatcher : public m1::Matcher {
public:
  using m1::Matcher::Matcher;
  using LeafSet=std::array<TargetGridLeafConstPtr,7>;
  std::vector<LeafSet> leaves(const Cloud& input,const Pose& pose) const {
    Cloud moved;
    pcl::transformPointCloud(input,moved,pose);
    std::vector<LeafSet> ids(input.size());
    std::vector<TargetGridLeafConstPtr> nearby;
    nearby.reserve(7);
    for(std::size_t i=0;i<input.size();++i) {
      target_cells_.getNeighborhoodAtPoint7(moved[i],nearby);
      need(nearby.size()<=ids[i].size(),"unexpected DIRECT7 topology");
      std::copy(nearby.begin(),nearby.end(),ids[i].begin());
    }
    return ids;
  }
};

inline m1::Vector eigenAxis(const m1::Matrix& h) {
  Eigen::SelfAdjointEigenSolver<m1::Matrix> es(h);
  return es.eigenvectors().col(0);
}

inline Eigen::Vector3f longitudinal(const m1::Matrix& h,const Pose& pose) {
  const auto r=h.bottomRightCorner<3,3>().eval();
  const Eigen::Matrix3d b=h.topRightCorner<3,3>();
  const Eigen::Matrix3d rr=r+Eigen::Matrix3d::Identity()*std::max(1e-9,r.trace()*1e-8);
  const Eigen::Matrix3d schur=h.topLeftCorner<3,3>()-b*rr.ldlt().solve(b.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(schur);
  return pose.topLeftCorner<3,3>()*es.eigenvectors().col(0).cast<float>();
}

inline m1::Vector tangent(const Pose& left,const Pose& right) {
  m1::Vector result;
  const Eigen::Matrix3f r=left.topLeftCorner<3,3>();
  result.head<3>()=(r.transpose()*(right.topRightCorner<3,1>()-left.topRightCorner<3,1>())).cast<double>();
  const Eigen::AngleAxisd a((r.transpose()*right.topLeftCorner<3,3>()).cast<double>());
  result.tail<3>()=5.*a.angle()*a.axis();
  return result;
}

struct Arm {
  std::string name;
  m1::Selection points;
  Pose terminal;
  Eigen::VectorXf posterior;
  int iterations;
  bool converged;
  double align_ms;
};

inline void diagnostics(int frame,const ros::Time& stamp,const Tracker& baseline,
                        AuditMatcher& matcher,pcl::Registration<Point,Point>::Ptr& registration,
                        const Cloud::ConstPtr& scan,std::ostream& branch,std::ostream& fidelity,
                        std::ostream& association,std::vector<Forecast>& forecasts) {
  const Pose seed=baseline.matrix();
  const auto before=baseline.logged_mean();
  const auto covariance=baseline.covariance();
  std::vector<Arm> arms;
  for(const std::string name:{"FULL","M1","RANDOM","VOXEL"}) {
    auto selected=m1::select(matcher,scan,seed,name,name=="FULL"?1.:.5,7,false);
    auto fork=baseline.r2_fork(registration);
    need((fork->logged_mean().array()==before.array()).all() &&
         (fork->covariance().array()==covariance.array()).all(),"fork state or covariance mismatch");
    const auto start=Clock::now();
    fork->correct(stamp,selected.selected);
    const double ms=1000*elapsed(start);
    arms.push_back(Arm{name,std::move(selected),matcher.getFinalTransformation(),fork->logged_mean(),
                       matcher.getFinalNumIteration(),matcher.hasConverged(),ms});
    forecasts.push_back(Forecast{frame,name,std::move(fork)});
  }
  const auto& full=arms.front();
  const auto n=scan->size();
  const auto axis=longitudinal(full.points.full,seed);
  const auto direction=eigenAxis(full.points.full);
  const auto movement=tangent(seed,full.terminal);
  for(const auto& arm:arms) {
    const auto k=arm.points.selected->size();
    const auto terminal_delta=tangent(full.terminal,arm.terminal);
    branch<<frame<<','<<stamp.toNSec()<<','<<arm.name<<','<<n<<','<<k<<','<<arm.iterations<<','<<arm.converged
          <<','<<arm.points.worst<<','<<arm.points.weak<<','<<arm.points.selection_ms<<','<<arm.align_ms
          <<','<<arm.points.queries<<','<<terminal_delta.head<3>().norm()<<','<<terminal_delta.tail<3>().norm()/5.*deg
          <<','<<axis.dot(arm.terminal.topRightCorner<3,1>()-full.terminal.topRightCorner<3,1>())<<',';
    list(branch,seed);branch<<',';list(branch,arm.terminal);branch<<',';
    list(branch,before);branch<<',';list(branch,covariance);branch<<',';
    list(branch,arm.posterior);branch<<',';list(branch,arm.posterior-before);branch<<'\n';
  }
  const auto reference_leaves=matcher.leaves(*scan,seed);
  for(const std::string path:{"WEAK_TRANSLATION","OPTIMIZER_CHORD"}) {
    const auto slots=path=="WEAK_TRANSLATION"?std::vector<double>{-.20,-.10,-.05,0.,.05,.10,.20}:
                                             std::vector<double>{0.,.25,.5,.75,1.};
    for(double u:slots) {
      Pose trial=seed;
      if(path=="WEAK_TRANSLATION") trial.topRightCorner<3,1>()+=float(u)*axis;
      else {
        trial.topRightCorner<3,1>()+=float(u)*(full.terminal.topRightCorner<3,1>()-seed.topRightCorner<3,1>());
        trial.topLeftCorner<3,3>()=Eigen::Quaternionf(seed.topLeftCorner<3,3>()).slerp(float(u),Eigen::Quaternionf(full.terminal.topLeftCorner<3,3>())).toRotationMatrix();
      }
      const auto sample=matcher.moments(*scan,trial);
      const auto leaves=matcher.leaves(*scan,trial);
      std::vector<bool> changed(n);
      std::size_t full_change=0;
      for(std::size_t i=0;i<n;++i) {
        changed[i]=leaves[i]!=reference_leaves[i];
        full_change+=changed[i];
      }
      m1::Matrix Href; m1::Vector Gref;
      const double score_ref=matcher.nativeDerivatives(scan,trial,Gref,Href)/n;
      const Eigen::Vector3d position_axis=axis.cast<double>();
      for(const auto& arm:arms) {
        const auto k=arm.points.selected->size();
        m1::Matrix Hp=m1::Matrix::Zero(), Hn;
        m1::Vector Gp=m1::Vector::Zero(), Gn;
        std::size_t changed_selected=0;
        for(int j:arm.points.retained) {
          Hp+=sample[j].information;
          Gp+=sample[j].gradient;
          changed_selected+=changed[j];
        }
        const double score=matcher.nativeDerivatives(arm.points.selected,trial,Gn,Hn)/k;
        const Eigen::Vector3d g=(Gn.head<3>()/k-Gref.head<3>()/n);
        const Eigen::Vector3d a=(trial.topLeftCorner<3,3>().transpose()*axis).cast<double>();
        const double weak_exact=-position_axis.dot(Href.topLeftCorner<3,3>()*position_axis)/n;
        const double weak_proxy=a.dot(Hp.topLeftCorner<3,3>()*a)/k;
        const double weak_step=std::abs(weak_exact)>1e-9?g.dot(position_axis)/weak_exact:0.;
        fidelity<<frame<<','<<arm.name<<','<<path<<','<<u<<','<<score_ref<<','<<score<<','<<score-score_ref
                <<','<<g.dot(position_axis)<<','<<(Gn/k-Gref/n).norm()<<','<<weak_exact<<','<<weak_proxy
                <<','<<weak_step<<','<<(-Hn/k+Href/n).norm()<<',';
        list(fidelity,-Hn/k);fidelity<<',';list(fidelity,Hp/k);fidelity<<',';
        list(fidelity,Gn/k);fidelity<<',';list(fidelity,axis);fidelity<<',';
        list(fidelity,direction);fidelity<<',';list(fidelity,movement);fidelity<<'\n';
        association<<frame<<','<<arm.name<<','<<path<<','<<u<<','<<n<<','<<k<<','<<full_change<<','<<changed_selected
                   <<','<<double(full_change)/n<<','<<double(changed_selected)/k<<'\n';
      }
    }
  }
  branch.flush();fidelity.flush();association.flush();
}
} // namespace r2
