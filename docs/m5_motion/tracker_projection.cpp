#include <hdl_localization/pose_estimator.hpp>
#include "../p64_r3_q11_r5_t13_tunnel_failure_prevention/instrument.hpp"
#include <hdl_localization/pose_system.hpp>
#include <hdl_localization/odom_system.hpp>
#include <kkl/alg/unscented_kalman_filter.hpp>
#include "subspace.hpp"

bool hdl_localization::PoseEstimator::correctProjectedMap(
    const Eigen::Matrix4f& guess,const Eigen::Matrix4f& pose,const Eigen::MatrixXf& basis) {
  if (basis.rows()!=6 || basis.cols()==0 || basis.cols()>=6 || !basis.allFinite() ||
      !pose.allFinite() || !guess.allFinite() || odom_ukf) return false;
  const Eigen::Quaterniond q0 = Eigen::Quaterniond(guess.topLeftCorner<3,3>().cast<double>()).normalized();
  Eigen::Quaternionf q(pose.topLeftCorner<3,3>());
  q.normalize();
  if(q0.coeffs().dot(q.coeffs().cast<double>())<0.) q.coeffs()*=-1.f;
  Eigen::VectorXf measurement(7);
  measurement << pose.topRightCorner<3,1>(),q.w(),q.x(),q.y(),q.z();
  const Eigen::MatrixXf projection=basis.transpose()*motion::tangent(q0).cast<float>();
  const Eigen::VectorXf prior_mean=ukf->getMean();
  const Eigen::MatrixXf prior_cov=ukf->getCov();
  ukf->correct(measurement,projection);
  Eigen::MatrixXf covariance=ukf->getCov();
  covariance=(.5f*(covariance+covariance.transpose())).eval();
  if(!ukf->getMean().allFinite() || !covariance.allFinite() ||
     Eigen::LLT<Eigen::MatrixXf>(covariance).info()!=Eigen::Success) {
    ukf->setMean(prior_mean);
    ukf->setCov(prior_cov);
    return false;
  }
  ukf->setCov(covariance);
  ++map_updates;
  return true;
}

Eigen::VectorXf hdl_localization::PoseEstimator::hypotheticalFullMap(const Eigen::Matrix4f& pose) const {
  auto shadow=*ukf;
  Eigen::Quaternionf q(pose.topLeftCorner<3,3>());
  q.normalize();
  if(q.coeffs().dot(quat().coeffs())<0.) q.coeffs()*=-1.f;
  Eigen::VectorXf measurement(7);
  measurement<<pose.topRightCorner<3,1>(),q.w(),q.x(),q.y(),q.z();
  shadow.correct(measurement);
  return shadow.getMean();
}
