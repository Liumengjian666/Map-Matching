#pragma once

#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace m8 {

// A conservative broad-phase for the unchanged PCL GICP correspondence rule.
// If the transformed source AABB is farther from the target AABB than
// corr_dist_threshold_, no source-target pair can pass GICP's Euclidean
// correspondence-distance gate. The result then matches PCL's no-correspondence
// path: not converged, zero iterations, final transform equal to the initial
// guess, and no map observation admitted by the existing decision hook.
class ExactAabbGicp final
    : public pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI,
                                                    pcl::PointXYZI> {
 public:
  using Base = pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI,
                                                      pcl::PointXYZI>;
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;
  using Matrix4 = Eigen::Matrix4f;

  void setInputTarget(const Cloud::ConstPtr& target) override {
    Base::setInputTarget(target);
    target_valid_ = bounds(*target, target_min_, target_max_);
  }

 protected:
  void computeTransformation(Cloud& output,
                             const Matrix4& guess) override {
    if (target_valid_ && input_ && can_prove_no_correspondence(*input_, guess)) {
      // PCL GICP transforms output by guess before discovering that its
      // correspondence set is empty. Keep that observable registration state.
      pcl::transformPointCloud(output, output, guess);
      final_transformation_ = guess;
      transformation_ = Matrix4::Identity();
      previous_transformation_ = Matrix4::Identity();
      nr_iterations_ = 0;
      converged_ = false;
      return;
    }
    Base::computeTransformation(output, guess);
  }

 private:
  static bool bounds(const Cloud& cloud, Eigen::Vector3f& lo,
                     Eigen::Vector3f& hi) {
    lo.setConstant(std::numeric_limits<float>::infinity());
    hi.setConstant(-std::numeric_limits<float>::infinity());
    bool found = false;
    for (const auto& point : cloud) {
      if (!pcl::isFinite(point)) continue;
      const Eigen::Vector3f p = point.getVector3fMap();
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
      found = true;
    }
    return found;
  }

  bool can_prove_no_correspondence(const Cloud& source,
                                   const Matrix4& guess) const {
    if (!guess.allFinite() || !std::isfinite(corr_dist_threshold_) ||
        corr_dist_threshold_ <= 0.)
      return false;

    Eigen::Vector3f source_min, source_max;
    if (!bounds(source, source_min, source_max)) return false;

    Eigen::Vector3f world_min =
        Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f world_max =
        Eigen::Vector3f::Constant(-std::numeric_limits<float>::infinity());
    for (int mask = 0; mask < 8; ++mask) {
      Eigen::Vector4f corner;
      for (int axis = 0; axis < 3; ++axis)
        corner[axis] = (mask & (1 << axis)) ? source_max[axis]
                                             : source_min[axis];
      corner[3] = 1.f;
      const Eigen::Vector3f world = (guess * corner).head<3>();
      if (!world.allFinite()) return false;
      world_min = world_min.cwiseMin(world);
      world_max = world_max.cwiseMax(world);
    }

    Eigen::Vector3f separation = Eigen::Vector3f::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      if (world_max[axis] < target_min_[axis])
        separation[axis] = target_min_[axis] - world_max[axis];
      else if (target_max_[axis] < world_min[axis])
        separation[axis] = world_min[axis] - target_max_[axis];
    }
    const double lower_bound_sq = separation.cast<double>().squaredNorm();
    const double threshold_sq = corr_dist_threshold_ * corr_dist_threshold_;
    return lower_bound_sq > threshold_sq;
  }

  Eigen::Vector3f target_min_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f target_max_ = Eigen::Vector3f::Zero();
  bool target_valid_ = false;
};

}  // namespace m8
