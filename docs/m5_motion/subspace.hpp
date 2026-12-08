#pragma once
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace motion {
using Mat6=Eigen::Matrix<double,6,6>;
using Vec6=Eigen::Matrix<double,6,1>;
using Tangent=Eigen::Matrix<double,6,7>;
struct Information {
  std::array<Mat6,2> split{Mat6::Zero(),Mat6::Zero()};
  std::array<size_t,2> count{};
  void add(size_t i,const Mat6& contribution) {
    const unsigned side=(std::uint32_t(i)*2654435761u)>>31;
    split[side]+=contribution;
    ++count[side];
  }
  Information& merge(const Information& rhs) {
    for(unsigned i=0;i<2;++i){split[i]+=rhs.split[i];count[i]+=rhs.count[i];}
    return *this;
  }
};
struct Space {
  size_t support=0;
  Vec6 eigen=Vec6::Zero();
  Mat6 basis=Mat6::Zero();
  double split_noise=0.;
  int rank=0;
};
inline Space describe(const Information& info) {
  Space out;
  out.support=info.count[0]+info.count[1];
  if(out.support<250 || !info.count[0] || !info.count[1]) return out;
  const Mat6 H=(info.split[0]+info.split[1])/double(out.support);
  if(!H.allFinite()) return out;
  const Mat6 first=info.split[0]/double(info.count[0]);
  const Mat6 second=info.split[1]/double(info.count[1]);
  out.split_noise=.5*(first-second).norm();
  Eigen::SelfAdjointEigenSolver<Mat6> eig(.5*(H+H.transpose()));
  if(eig.info()!=Eigen::Success || !std::isfinite(out.split_noise))return out;
  out.eigen=eig.eigenvalues();
  // Use the resolution of the input Jacobians, not spread in stronger modes.
  const double floor=std::numeric_limits<float>::epsilon()*out.eigen.maxCoeff();
  for(int i=5;i>=0;--i) {
    if(out.eigen(i)<=floor) break;
    const Vec6 direction=eig.eigenvectors().col(i);
    if(direction.dot(first*direction)>floor && direction.dot(second*direction)>floor)
      out.basis.col(out.rank++)=direction;
  }
  return out;
}
inline Tangent tangent(const Eigen::Quaterniond& predicted) {
  Tangent B=Tangent::Zero();
  B.topLeftCorner<3,3>().setIdentity();
  for(int i=0;i<3;++i) {
    Eigen::Quaterniond direction(0.,0.,0.,0.);
    direction.coeffs()[i]=1.;
    const auto e=predicted*direction;
    B.block<1,4>(i+3,3)<<10*e.w(),10*e.x(),10*e.y(),10*e.z();
  }
  return B;
}
}
