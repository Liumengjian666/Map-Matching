#include <chrono>
#include <unordered_map>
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
#include "weighted_ndt.h"
#include "weighted_ndt_impl.hpp"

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

template<class Backend> class Native : public Backend {
  using Backend::input_; using Backend::target_cells_;
  using Backend::outlier_ratio_; using Backend::resolution_;
  using Backend::gauss_d1_; using Backend::gauss_d2_; using Backend::gauss_d3_;
  using Backend::computeDerivatives; using Backend::computeHessian;
  using Backend::convertTransform; using Backend::align;
  using Backend::getFinalTransformation; using Backend::hasConverged; using Backend::getFinalNumIteration;
public:
  explicit Native(const Cloud::Ptr& target, float size) {
    this->setResolution(size);
    this->setTransformationEpsilon(.01);
    this->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    this->setNumThreads(1);
    this->setInputTarget(target);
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

  void associations(const Vector& x, const std::string& path) {
    using Leaf=typename Backend::TargetGridLeafConstPtr;
    std::unordered_map<Leaf,std::size_t> keys;
    for (const auto& row : this->target_cells_.getLeaves()) keys[&row.second]=row.first;
    Eigen::Matrix4f t;
    Cloud world;
    this->convertTransform(x,t);
    pcl::transformPointCloud(*this->input_,world,t);
    std::vector<Leaf> neighbors;
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot open association record");
    for (const auto& point : world) {
      this->target_cells_.getNeighborhoodAtPoint7(point,neighbors);
      std::vector<std::size_t> indices;
      for (const auto* leaf : neighbors) indices.push_back(keys.at(leaf));
      std::sort(indices.begin(),indices.end());
      for (const auto index : indices) output << index << ' ';
      for (std::size_t k=indices.size(); k<7; ++k) output << "-1 ";
      output << '\n';
    }
  }

  void score(const Vector& parameters, std::ostream& output, bool scalar) {
    Vector gradient;
    Matrix hessian;
    Eigen::Matrix4f transform;
    Cloud transformed;
    convertTransform(parameters, transform);
    pcl::transformPointCloud(*input_, transformed, transform);
    auto x = parameters;
    const auto reward = computeDerivatives(gradient, hessian, transformed, x, true);
    if (scalar) computeHessian(hessian, transformed, x);
    output << reward << ' ' << gradient.transpose();
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j) output << ' ' << hessian(i,j);
  }

  void optimize(const Vector& parameters, std::ostream& output) {
    Eigen::Matrix4f transform;
    Cloud aligned;
    convertTransform(parameters, transform);
    const auto start=std::chrono::steady_clock::now();
    align(aligned, transform);
    const auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    const auto t = getFinalTransformation();
    output << hasConverged() << ' ' << getFinalNumIteration() << ' ' << elapsed << ' ' << this->getTransformationProbability();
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

    Native<pclomp::NormalDistributionsTransform<Point,Point>> native(map, std::stof(argv[2]));
    const std::string prefix(argv[8]), mode(argv[7]);
    if (mode == "export") {
      std::ofstream cells(prefix+".cells"), points(prefix+".xyz");
      native.cells(cells);
      points << std::setprecision(10);
      for (const auto& p : *source) points << p.x << ' ' << p.y << ' ' << p.z << '\n';
      return 0;
    }
    Native<pclomp::WeightedNormalDistributionsTransform<Point,Point>> weighted(map,std::stof(argv[2]));
    std::ifstream cases(argv[6]);
    if(!cases) throw std::runtime_error("cannot read cases");
    std::string id,engine,file;
    std::cout << std::setprecision(17);
    while(cases>>id>>engine>>file) {
      Vector x;
      for(int i=0;i<6;++i) cases>>x[i];
      if(!cases) throw std::runtime_error("invalid pose");
      Cloud::Ptr selected(new Cloud);
      std::vector<double> weights;
      if(file=="-") {
        selected=source;
        weights.assign(source->size(),1.);
      } else {
        std::ifstream set(file);
        std::size_t index;
        double weight;
        while(set>>index>>weight) {
          selected->push_back(source->at(index));
          weights.push_back(weight);
        }
        if(!set.eof() || selected->empty()) throw std::runtime_error("invalid selection");
      }
      std::cout<<id<<' ';
      if(engine=="N") {
        native.setInputSource(selected);
        if(mode=="association") native.associations(x,prefix+id+".cells.tsv");
        else if(mode=="align") native.optimize(x,std::cout);
        else native.score(x,std::cout,mode=="scalar");
      } else if(engine=="W") {
        weighted.setInputSource(selected);
        weighted.setSourceWeights(std::move(weights));
        if(mode=="align") {
          weighted.optimize(x,std::cout);
          std::cout<<' '<<weighted.line_search_hessian_calls;
          for(const auto& t:weighted.iteration_poses)
            for(int i=0;i<3;++i) for(int j=0;j<4;++j) std::cout<<' '<<t(i,j);
        } else {
          weighted.score(x,std::cout,mode=="scalar");
        }
      } else throw std::runtime_error("unknown engine");
      std::cout<<'\n';
    }
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
