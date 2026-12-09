#include "gicp_exact_aabb.hpp"

#include <pcl/registration/gicp.h>

#include <cmath>
#include <iostream>
#include <random>

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
using Matrix4 = Eigen::Matrix4f;

Cloud::Ptr cloud(std::uint32_t seed, float x_offset) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> d(-2.f, 2.f);
  Cloud::Ptr result(new Cloud);
  result->reserve(80);
  for (int i = 0; i < 80; ++i) {
    Point p;
    p.x = d(rng) + x_offset;
    p.y = d(rng);
    p.z = d(rng);
    p.intensity = static_cast<float>(i);
    result->push_back(p);
  }
  result->width = static_cast<std::uint32_t>(result->size());
  result->height = 1;
  result->is_dense = true;
  return result;
}

bool same_transform(const Matrix4& a, const Matrix4& b) {
  return (a - b).cwiseAbs().maxCoeff() < 1e-5f;
}

bool run_case(bool separated) {
  auto target = cloud(17, 0.f);
  auto source = cloud(17, separated ? 10.f : -.1f);
  Matrix4 guess = Matrix4::Identity();
  if (!separated) guess(0, 3) = .1f;

  pcl::GeneralizedIterativeClosestPoint<Point, Point> standard;
  standard.setInputTarget(target);
  standard.setInputSource(source);
  standard.setMaximumIterations(25);
  standard.setMaxCorrespondenceDistance(1.);
  standard.setTransformationEpsilon(.001);
  Cloud standard_output;
  standard.align(standard_output, guess);

  m8::ExactAabbGicp guarded;
  guarded.setInputTarget(target);
  guarded.setInputSource(source);
  guarded.setMaximumIterations(25);
  guarded.setMaxCorrespondenceDistance(1.);
  guarded.setTransformationEpsilon(.001);
  Cloud guarded_output;
  guarded.align(guarded_output, guess);

  if (standard.hasConverged() != guarded.hasConverged() ||
      !same_transform(standard.getFinalTransformation(),
                      guarded.getFinalTransformation()) ||
      standard_output.size() != guarded_output.size())
    return false;
  for (std::size_t i = 0; i < standard_output.size(); ++i) {
    const Eigen::Vector3f a = standard_output[i].getVector3fMap();
    const Eigen::Vector3f b = guarded_output[i].getVector3fMap();
    if ((a - b).norm() > 1e-5f) return false;
  }
  return true;
}

int main() {
  if (!run_case(false)) {
    std::cerr << "overlap-case output differs from PCL GICP\n";
    return 1;
  }
  if (!run_case(true)) {
    std::cerr << "no-pair case output differs from PCL GICP\n";
    return 2;
  }
  std::cout << "GICP exact AABB guard equivalence PASS\n";
  return 0;
}
