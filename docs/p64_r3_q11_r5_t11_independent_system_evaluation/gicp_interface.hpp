#pragma once
#include <pcl/registration/registration.h>
#include <pcl/point_types.h>

using GicpRegistration = pcl::Registration<pcl::PointXYZI,pcl::PointXYZI>;
GicpRegistration::Ptr make_gicp(pcl::PointCloud<pcl::PointXYZI>::ConstPtr map);
