#include "scoring_profile.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>

#include <pcl/io/pcd_io.h>

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: weak_ndt_curve MAP CASES_TSV\n";
    return 2;
  }
  q1::Cloud::Ptr map(new q1::Cloud);
  if (pcl::io::loadPCDFile(argv[1], *map) != 0) return 2;
  q1::Scorer scorer(map);
  std::ifstream cases(argv[2]);
  if (!cases) return 2;
  std::cout << "frame,protocol,offset_m,source_points,associated,native_reward\n"
            << std::setprecision(12);
  int frame;
  std::string protocol, filename;
  while (cases >> frame >> protocol >> filename) {
    q1::Pose fixed = q1::Pose::Identity();
    Eigen::Vector3f axis;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 4; ++j) cases >> fixed(i, j);
    }
    cases >> axis.x() >> axis.y() >> axis.z();
    if (!cases || axis.norm() < .99f || !axis.allFinite()) return 2;
    axis.normalize();
    q1::Cloud::Ptr raw(new q1::Cloud);
    if (pcl::io::loadPCDFile(filename, *raw) != 0) return 2;
    const auto source = q1::downsample(raw);
    for (int k = -40; k <= 40; ++k) {
      const float offset = .05f * k;
      q1::Pose candidate = fixed;
      candidate.block<3, 1>(0, 3) += offset * axis;
      const auto value = scorer.fixed(*source, candidate);
      std::cout << frame << ',' << protocol << ',' << offset << ',' << source->size() << ','
                << value.associated << ',' << value.native << '\n';
    }
  }
  return cases.eof() ? 0 : 2;
}
