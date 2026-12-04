#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
using Vector = Eigen::Matrix<double, 6, 1>;
using Matrix = Eigen::Matrix<double, 6, 6>;

Cloud::Ptr cloud(const std::string& file, float leaf) {
  Cloud::Ptr original(new Cloud);
  if (pcl::io::loadPCDFile(file, *original) < 0 || original->empty())
    throw std::runtime_error("invalid input PCD: " + file);
  if (leaf <= 0) return original;
  pcl::VoxelGrid<Point> sampler;
  sampler.setLeafSize(leaf, leaf, leaf);
  sampler.setInputCloud(original);
  Cloud::Ptr output(new Cloud);
  sampler.filter(*output);
  return output;
}

class Native : public pclomp::NormalDistributionsTransform<Point, Point> {
public:
  explicit Native(const Cloud::Ptr& target, float size) {
    setResolution(size);
    setTransformationEpsilon(.01);
    setNeighborhoodSearchMethod(pclomp::DIRECT7);
    setNumThreads(1);
    setInputTarget(target);
    // Match computeTransformation's parameter refresh at the selected grid size.
    const auto c1 = 10 * (1 - outlier_ratio_);
    const auto c2 = outlier_ratio_ / std::pow(resolution_, 3);
    gauss_d3_ = -std::log(c2);
    gauss_d1_ = -std::log(c1+c2)-gauss_d3_;
    gauss_d2_ = -2*std::log((-std::log(c1*std::exp(-.5)+c2)-gauss_d3_)/gauss_d1_);
  }

  void cells(std::ostream& output) {
    output << std::setprecision(17);
    for (const auto& entry : target_cells_.getLeaves()) {
      const auto& cell = entry.second;
      if (cell.nr_points < 6) continue;
      const auto m = cell.getMean();
      const auto w = cell.getInverseCov();
      output << m.transpose();
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) output << ' ' << w(i,j);
      output << ' ' << cell.nr_points << '\n';
    }
  }

  void score(const Vector& parameters, std::ostream& output) {
    Vector gradient;
    Matrix hessian;
    Eigen::Matrix4f transform;
    Cloud transformed;
    convertTransform(parameters, transform);
    pcl::transformPointCloud(*input_, transformed, transform);
    auto x = parameters;
    const auto reward = computeDerivatives(gradient, hessian, transformed, x, true);
    output << reward << ' ' << gradient.transpose();
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j) output << ' ' << hessian(i,j);
  }

  void optimize(const Vector& parameters, std::ostream& output) {
    Eigen::Matrix4f transform;
    Cloud aligned;
    convertTransform(parameters, transform);
    align(aligned, transform);
    const auto t = getFinalTransformation();
    output << hasConverged() << ' ' << getFinalNumIteration();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 4; ++j) output << ' ' << t(i,j);
  }
};

int main(int argc, char** argv) {
  if (argc != 9) {
    std::cerr << "native_probe MAP GRID TARGET_LEAF SOURCE SOURCE_LEAF CASES MODE OUTPUT_PREFIX\n";
    return 2;
  }
  try {
    auto map = cloud(argv[1], std::stof(argv[3]));
    auto source = cloud(argv[4], std::stof(argv[5]));
    Native ndt(map, std::stof(argv[2]));
    const std::string prefix(argv[8]);
    if (std::string(argv[7]) == "export") {
      std::ofstream cells(prefix + ".cells"), points(prefix + ".xyz");
      ndt.cells(cells);
      points << std::setprecision(10);
      for (const auto& p : *source) points << p.x << ' ' << p.y << ' ' << p.z << '\n';
    }
    std::ifstream cases(argv[6]);
    if (!cases) throw std::runtime_error("cannot read cases");
    std::string id;
    std::cout << std::setprecision(17);
    while (cases >> id) {
      Vector x;
      for (int i = 0; i < 6; ++i) cases >> x[i];
      if (!cases) throw std::runtime_error("invalid pose case");
      std::cout << id << ' ';
      const std::string mode(argv[7]);
      if (mode == "align" || mode == "timed-align") {
        std::string indices;
        if (!(cases >> indices)) throw std::runtime_error("missing selection file");
        Cloud::Ptr selected(new Cloud);
        if (indices == "-") selected = source;
        else {
          std::ifstream list(indices);
          if (!list) throw std::runtime_error("cannot read selection");
          std::size_t i;
          while (list >> i) selected->push_back(source->at(i));
          if (selected->empty()) throw std::runtime_error("empty selection");
        }
        ndt.setInputSource(selected);
        const auto started = std::chrono::steady_clock::now();
        ndt.optimize(x, std::cout);
        if (mode == "timed-align")
          std::cout << ' ' << std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      } else {
        ndt.setInputSource(source);
        ndt.score(x, std::cout);
      }
      std::cout << '\n';
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
