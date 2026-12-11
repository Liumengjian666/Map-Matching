#pragma once
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace m2 {
using Mat6=Eigen::Matrix<double,6,6>;
using Mat3=Eigen::Matrix3d;
enum class State { NORMAL, DEGENERATE, UNCERTAIN };
inline const char* name(State state) {
  if(state==State::NORMAL) return "NORMAL";
  if(state==State::DEGENERATE) return "DEGENERATE";
  return "UNCERTAIN";
}

// Matrices are raw sums. At a common pose both halves use the same coordinates.
struct Information {
  Mat6 sum=Mat6::Zero();
  std::array<Mat6,2> split{Mat6::Zero(),Mat6::Zero()};
  std::size_t count=0,hits=0;
  std::array<std::size_t,2> counts{};
  double weights=0.,weights_squared=0.;
  void add(int index,const Mat6& matrix,double weight) {
    const std::size_t slot=(std::uint32_t(index)*2654435761u)>>31;
    sum+=matrix;
    split[slot]+=matrix;
    ++count;
    ++counts[slot];
    if(weight>0.) ++hits;
    weights+=weight;
    weights_squared+=weight*weight;
  }
  double effective() const {return weights_squared>0.?weights*weights/weights_squared:0.;}
  double fraction() const {return count>0?effective()/count:0.;}
};

template<int N> struct Spectrum {
  using Matrix=Eigen::Matrix<double,N,N>;
  using Vector=Eigen::Matrix<double,N,1>;
  Vector values=Vector::Zero();
  Matrix vectors=Matrix::Identity(),projection=Matrix::Zero();
  int dim=0;
  double rms_split=0.,gap=0.,cutoff=0.,reliability=0.;
  bool valid=false,ambiguous=false;
};

inline Mat3 pinv(const Mat3& matrix) {
  Eigen::SelfAdjointEigenSolver<Mat3> eig((matrix+matrix.transpose())*.5);
  if(eig.info()!=Eigen::Success) return Mat3::Zero();
  const auto values=eig.eigenvalues();
  const double cutoff=std::max(1e-12,values.maxCoeff()*1e-8);
  Eigen::Vector3d inv;
  for(int i=0;i<3;++i) inv[i]=values[i]>cutoff?1./values[i]:0.;
  return eig.eigenvectors()*inv.asDiagonal()*eig.eigenvectors().transpose();
}
struct Marginals {
  Mat3 translation=Mat3::Zero(),rotation=Mat3::Zero();
};
inline Marginals condition(const Mat6& matrix) {
  const Mat3 t=matrix.topLeftCorner<3,3>();
  const Mat3 r=matrix.bottomRightCorner<3,3>();
  const Mat3 tr=matrix.topRightCorner<3,3>();
  return {t-tr*pinv(r)*tr.transpose(),r-tr.transpose()*pinv(t)*tr};
}

template<int N>
Spectrum<N> eigenspace(const Eigen::Matrix<double,N,N>& m,
                       const Eigen::Matrix<double,N,N>& a,
                       const Eigen::Matrix<double,N,N>& b,double ratio,double absolute) {
  Spectrum<N> out;
  Eigen::SelfAdjointEigenSolver<typename Spectrum<N>::Matrix> eig((m+m.transpose())*.5);
  if(eig.info()!=Eigen::Success) return out;
  out.values=eig.eigenvalues();
  out.vectors=eig.eigenvectors();
  const double max=out.values[N-1];
  if(max<absolute || out.values[0]<-1e-7*std::max(max,1.)) return out;
  out.values=out.values.cwiseMax(0.);
  out.cutoff=std::max(absolute,ratio*max);
  // Frobenius norm bounds spectral variation between these two empirical splits;
  // this is a repeatability proxy, no bound for a different scan or map.
  out.rms_split=.5*(a-b).norm();
  const double uncertainty=std::max(out.rms_split,.01*max);
  for(int j=0;j<N;++j) if(out.values[j]<=out.cutoff) ++out.dim;
  if(out.dim==N) return out;
  if(out.dim==0) {
    out.gap=out.values[0]-out.cutoff;
    out.ambiguous=out.gap<=uncertainty;
  } else {
    out.gap=out.values[out.dim]-out.values[out.dim-1];
    out.ambiguous=out.gap<=2.*uncertainty ||
      out.values[out.dim]-out.cutoff<=uncertainty || out.cutoff-out.values[out.dim-1]<=uncertainty;
    if(!out.ambiguous) {
      const auto basis=out.vectors.leftCols(out.dim);
      out.projection.noalias()=basis*basis.transpose();
    }
  }
  out.reliability=std::clamp(1.-2.*uncertainty/std::max(out.gap,1e-12),0.,1.);
  out.valid=true;
  return out;
}

struct Result {
  State state=State::UNCERTAIN;
  bool support=false,pose_safe_for_reduction_hint=false;
  Mat6 mean=Mat6::Zero();
  Marginals marginal;
  Spectrum<6> global;
  Spectrum<3> translation,rotation;
};

inline Result evaluate(const Information& input,double length=5.) {
  Result out;
  out.support=input.count>=250&&input.hits>=250&&input.fraction()>=.15&&input.counts[0]>0&&input.counts[1]>0;
  if(!out.support||!input.sum.allFinite()) return out;
  Eigen::Matrix<double,6,1> scale;
  scale<<1.,1.,1.,5./length,5./length,5./length;
  const auto D=scale.asDiagonal();
  out.mean=D*(input.sum/double(input.count))*D;
  const Mat6 a=D*(input.split[0]/double(input.counts[0]))*D;
  const Mat6 b=D*(input.split[1]/double(input.counts[1]))*D;
  out.marginal=condition(out.mean);
  const auto a_s=condition(a),b_s=condition(b);
  out.global=eigenspace<6>(out.mean,a,b,.12,1.);
  out.translation=eigenspace<3>(out.marginal.translation,a_s.translation,b_s.translation,.55,1.);
  out.rotation=eigenspace<3>(out.marginal.rotation,a_s.rotation,b_s.rotation,.18,1.);
  const auto& t=out.translation;
  const auto& r=out.rotation;
  const auto& g=out.global;
  if(!g.valid||!t.valid||!r.valid) return out;
  const bool weak=(t.dim>0&&!t.ambiguous)||(r.dim>0&&!r.ambiguous)||(g.dim>0&&!g.ambiguous);
  if(weak) out.state=State::DEGENERATE;
  else if(!t.ambiguous&&!r.ambiguous&&!g.ambiguous) out.state=State::NORMAL;
  out.pose_safe_for_reduction_hint=out.state==State::NORMAL&&!t.ambiguous&&!r.ambiguous&&!g.ambiguous;
  return out;
}
}
