#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <cmath>
#include <limits>

namespace frontend {
constexpr double chi2_6_99=16.811893829770927;

// This is an admission score, not an alternative filter correction.
inline double innovation(const Eigen::Matrix4f& predicted,const Eigen::Matrix4f& candidate,
                         const Eigen::MatrixXf& P) {
  if(!predicted.allFinite() || !candidate.allFinite() || P.rows()!=16 || P.cols()!=16 || !P.allFinite())
    return std::numeric_limits<double>::infinity();
  const Eigen::Quaterniond q0(predicted.topLeftCorner<3,3>().cast<double>());
  Eigen::Quaterniond q1(candidate.topLeftCorner<3,3>().cast<double>());
  if(q0.dot(q1)<0.) q1.coeffs()=-q1.coeffs();
  Eigen::Matrix<double,6,16> J=Eigen::Matrix<double,6,16>::Zero();
  J.topLeftCorner<3,3>().setIdentity();
  for(int i=0;i<3;++i){
    Eigen::Quaterniond direction(0.,0.,0.,0.);
    direction.coeffs()[i]=1.;
    const auto tangent=q0*direction;
    J.block<1,4>(i+3,6)<<2*tangent.w(),2*tangent.x(),2*tangent.y(),2*tangent.z();
  }
  Eigen::Matrix<double,6,1> change;
  change.head<3>()=(candidate.topRightCorner<3,1>()-predicted.topRightCorner<3,1>()).cast<double>();
  change.tail<3>()=2.*(q0.conjugate()*q1).vec();
  Eigen::Matrix<double,6,6> S=J*P.cast<double>()*J.transpose();
  S=(.5*(S+S.transpose())).eval();
  // Original pose measurement noise: 0.01 m², 0.001 for each quaternion coordinate.
  // Tangent projection multiplies each angular component by 2.
  S.diagonal().head<3>().array()+=.01;
  S.diagonal().tail<3>().array()+=.004;
  Eigen::LDLT<Eigen::Matrix<double,6,6>> solve(S);
  if(solve.info()!=Eigen::Success || !solve.isPositive())
    return std::numeric_limits<double>::infinity();
  const double statistic=change.dot(solve.solve(change));
  return std::isfinite(statistic)&&statistic>=0.?statistic:std::numeric_limits<double>::infinity();
}
}
