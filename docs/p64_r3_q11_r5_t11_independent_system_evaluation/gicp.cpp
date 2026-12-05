#include "gicp_interface.hpp"
#include <pcl/registration/gicp.h>

GicpRegistration::Ptr make_gicp(pcl::PointCloud<pcl::PointXYZI>::ConstPtr map) {
  auto* gicp = new pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI>;
  gicp->setInputTarget(map);
  gicp->setMaximumIterations(25);
  gicp->setMaxCorrespondenceDistance(1.);
  gicp->setTransformationEpsilon(.001);
  return GicpRegistration::Ptr(gicp);
}
