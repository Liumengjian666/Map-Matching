#include "gicp_interface.hpp"
#include "gicp_exact_aabb.hpp"

GicpRegistration::Ptr make_gicp(
    pcl::PointCloud<pcl::PointXYZI>::ConstPtr map) {
  auto* gicp = new m8::ExactAabbGicp;
  gicp->setInputTarget(map);
  gicp->setMaximumIterations(25);
  gicp->setMaxCorrespondenceDistance(1.);
  gicp->setTransformationEpsilon(.001);
  return GicpRegistration::Ptr(gicp);
}
