#include <hdl_localization/pose_estimator.hpp>
#include "../p64_r3_q11_r5_t13_tunnel_failure_prevention/instrument.hpp"
#include <hdl_localization/pose_system.hpp>
#include <kkl/alg/unscented_kalman_filter.hpp>

void hdl_localization::PoseEstimator::importAuthorState(
    const Eigen::VectorXf& mean, const ros::Time& state_time,
    const ros::Time& observation_time) {
  if (mean.size()!=16 || !mean.allFinite() || state_time.isZero() ||
      observation_time.isZero() || observation_time>state_time)
    throw std::runtime_error("Invalid author state");
  ukf->setMean(mean);
  init_stamp=prev_stamp=state_time;
  last_correction_stamp=observation_time;
  last_observation=matrix();
}
