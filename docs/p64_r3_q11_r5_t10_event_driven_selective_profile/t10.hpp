#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <cmath>
#include <cstdlib>
#include <string>

namespace t10 {
inline std::string option(const char* key, const char* fallback) {
  const auto* value = std::getenv(key);
  return value ? value : fallback;
}
inline const std::string screen_arm = option("T10_SCREEN","B0");
inline const std::string risk_arm = option("T10_RISK","C0");
inline const std::string profile_arm = option("T10_PROFILE","E0");
inline const bool audit = std::getenv("T10_AUDIT") != nullptr;
inline const bool light_diagnostics = std::getenv("T10_LIGHT_DIAGNOSTICS") != nullptr;
using Mat6 = Eigen::Matrix<double,6,6>;
using Vec6 = Eigen::Matrix<double,6,1>;

struct NativeObservation {
  const void* solver = nullptr;
  Mat6 h = Mat6::Zero();
  Vec6 chart = Vec6::Zero();
  unsigned hits = 0;
  bool valid = false;
};
inline thread_local NativeObservation native;

struct Spectrum {
  Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  Eigen::Vector3d eigen = Eigen::Vector3d::Zero();
  double ratio = 1.;
  bool valid = false;
};

inline Spectrum spectrum(const Mat6& value) {
  Spectrum out;
  const Mat6 H = ((value + value.transpose())*.5).eval();
  if (!H.allFinite()) return out;
  const Eigen::Matrix3d rot = H.bottomRightCorner<3,3>();
  Eigen::LLT<Eigen::Matrix3d> chol(rot);
  if(chol.info()!=Eigen::Success) return out;
  const Eigen::Matrix3d conditioned = H.topLeftCorner<3,3>()-
      H.topRightCorner<3,3>()*chol.solve(H.bottomLeftCorner<3,3>());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(conditioned);
  if(eigen.info()!=Eigen::Success || eigen.eigenvalues().sum()<=0 ||
     eigen.eigenvalues().minCoeff() < -1e-8*eigen.eigenvalues().norm()) return out;
  out.eigen=eigen.eigenvalues();
  out.axis=eigen.eigenvectors().col(0);
  if(out.axis.x()<0)out.axis*=-1;
  out.ratio=std::max(0.,out.eigen[0]/out.eigen.sum());
  out.valid=true;
  return out;
}

inline Spectrum native_spectrum() {
  if(!native.valid)return {};
  Vec6 scale;scale<<1,1,1,.2,.2,.2;
  return spectrum(-(scale.asDiagonal()*native.h*scale.asDiagonal()));
}

struct Risk {
  double previous_score = 0., previous_coverage = 0.;
  double score_drop = 0., support_drop = 0.;
  double reward = 0., coverage = 0.;
  double innovation = 0., normalized = 0.;
  unsigned weak_ticks = 0;
  bool converged = false, pending = false;
  bool probe = false;
  int state = 0;
  std::string reason = "NORMAL";

  void observe(double score, double support, bool stable) {
    reward=score;coverage=support;converged=stable;
    score_drop=previous_score>0?std::max(0.,(previous_score-score)/previous_score):0.;
    support_drop=previous_coverage>0?std::max(0.,(previous_coverage-support)/previous_coverage):0.;
    previous_score=score;previous_coverage=support;
  }

  bool detect_event(bool weak,const Eigen::Vector3d& axis,const Eigen::Vector3d& shift,
                    const Eigen::Matrix3d& cov) {
    innovation=std::abs(axis.dot(shift));
    normalized=innovation/std::sqrt(std::max(.0025,(axis.transpose()*cov*axis).value()));
    probe=false;
    if(!weak){
      weak_ticks=0;pending=false;state=0;reason="NORMAL";
      return false;
    }
    ++weak_ticks;state=1;reason="WEAK_STABLE";
    const bool inconsistent=innovation>.25 && normalized>.60;
    const bool degraded_reward=score_drop>.035 && support_drop>.015;
    if(risk_arm=="C0")reason="WEAK_ALWAYS";
    else if(inconsistent)reason="INNOVATION";
    else if(risk_arm=="C2" && (!converged||degraded_reward))reason="NATIVE_DEGRADATION";
    else if(risk_arm=="C2" && pending)reason="UNRESOLVED";
    else if(risk_arm=="C2" && (weak_ticks==1 || weak_ticks%6==0)){
      probe=true;reason="PERIODIC_EXAM";
    }
    if(reason=="WEAK_STABLE")return false;
    state=2;return true;
  }
  void completed(bool switched, bool competing, bool admitted){
    pending=competing&&!admitted&&!probe;
    if(switched)pending=false;
  }
};
inline thread_local Risk risk;
}
