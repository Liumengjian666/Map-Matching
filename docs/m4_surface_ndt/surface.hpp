#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

#include <bievr_lio/ls_optimizer.h>
#include <bievr_lio/utils.h>
#include <pcl/point_types.h>
#include <pclomp/voxel_grid_covariance_omp.h>
#include <tbb/parallel_reduce.h>

namespace surface {
using Grid=pclomp::VoxelGridCovariance<pcl::PointXYZI>;
using Leaf=Grid::Leaf;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using J36=Eigen::Matrix<double,3,6>;
using V6=bievr::Vector6;
using M66=bievr::Matrix66;
using T=bievr::Transform;

struct Fine {
  V normal, gradient;
  double residual=0.;
};

inline bool height(const bievr::Voxel& voxel, double inv, const V& x, Fine& out) {
  const auto& frame=voxel.T_C_W_;
  const V p=frame*x;
  const double u=inv*p.x(), v=inv*p.y();
  const auto& raster=voxel.bump_smoothed_;
  const auto& w=voxel.bump_weights_;
  const int i=std::floor(u), j=std::floor(v);
  if(i<0 || j<0 || i+1>=raster.cols() || j+1>=raster.rows() ||
     w(j,i)<=0 || w(j+1,i)<=0 || w(j,i+1)<=0 || w(j+1,i+1)<=0) return false;
  const double a=u-i,b=v-j;
  const double h0=raster(j,i),h1=raster(j,i+1),h2=raster(j+1,i),h3=raster(j+1,i+1);
  const double lower=(1-a)*h0+a*h1, upper=(1-a)*h2+a*h3;
  out.normal=frame.linear().row(2);
  out.gradient=frame.linear().transpose()*V(-inv*((1-b)*(h1-h0)+b*(h3-h2)),
                                             -inv*(upper-lower),1);
  out.residual=p.z()-((1-b)*lower+b*upper);
  return std::isfinite(out.residual) && out.gradient.allFinite();
}

struct Kernel {
  double amplitude,decay;
  double reward(double d) const {
    const float exponent=std::exp(-.5f*float(decay)*float(d));
    const float gate=float(decay)*exponent;
    return (gate>=0 && gate<=1) ? float(amplitude*exponent):0.;
  }
};

struct PointTerms {
  const Leaf* leaf=nullptr;
  const bievr::Voxel* patch=nullptr;
  std::array<const Leaf*,7> neighbors{};
  uint8_t used=0;
  double native=0., delta=0., selected_raw=0.;
};

struct Eval {
  double reward=0.,native=0.;
  size_t coarse_queries=0,leaf_pairs=0, direct=0, fine_queries=0, chart=0, valid=0, replaced=0;
  V6 grad=V6::Zero();
  M66 psd=M66::Zero();
  void merge(const Eval& other) {
    reward+=other.reward; native+=other.native;
    coarse_queries+=other.coarse_queries; leaf_pairs+=other.leaf_pairs;direct+=other.direct;
    fine_queries+=other.fine_queries;chart+=other.chart;valid+=other.valid;replaced+=other.replaced;
    grad+=other.grad; psd+=other.psd;
  }
};

inline T step(const T& pose,const V6& d) {
  const V rot=d.tail<3>()/5.;
  const double norm=rot.norm();
  T result=pose;
  if(norm>0) result.linear()=pose.linear()*Eigen::AngleAxisd(norm,rot/norm).toRotationMatrix();
  result.translation()+=pose.linear()*d.head<3>();
  return result;
}

struct Result {
  T pose;
  Eval initial,final;
  size_t iterations=0,trials=0,rejected_support=0,total_coarse_queries=0,total_fine_queries=0;
};

class Objective {
 public:
  Objective(const Grid& coarse,const bievr::BIEVRMap& fine,Kernel kernel)
      : coarse_(coarse),fine_(fine),kernel_(kernel) {}

  Eval evaluate(const bievr::Pointcloud& points,const T& pose,bool conditioned,
                std::vector<PointTerms>* terms=nullptr,bool derivatives=false) const;

  Result optimize(const bievr::Pointcloud& points,const T& seed,std::ostream* trials=nullptr) const;
  double fixedTrial(const bievr::Pointcloud&,const T&,const std::vector<PointTerms>&) const;
 private:
  const Grid& coarse_;
  const bievr::BIEVRMap& fine_;
  Kernel kernel_;
};
}
