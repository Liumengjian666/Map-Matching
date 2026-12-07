#pragma once
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <type_traits>
#include <typeinfo>

namespace t13 {
inline thread_local std::ofstream trace;
inline thread_local int frame = -1;
struct Protection {
  Eigen::Vector3f axis = Eigen::Vector3f::Zero();
  float step = 0.f;
  float inflation = 0.f;
};
inline thread_local Protection protection;
template<class M, class V>
void inflate(M& S, const Eigen::MatrixBase<V>& innovation) {
  auto& policy = protection;
  if (policy.step == 0.f || S.rows() != 7) return;
  Eigen::Matrix<float, 7, 1> q = Eigen::Matrix<float, 7, 1>::Zero();
  q.head<3>() = policy.axis;
  const auto chol = S.ldlt();
  if (chol.info() != Eigen::Success || !chol.isPositive()) return;
  const Eigen::Matrix<float, 7, 1> direction = chol.solve(q);
  const float a = q.dot(direction);
  if (!(a > 0.f)) return;
  const float rho = direction.dot(innovation) / a;
  if (rho * policy.step >= 0.f) return;
  const float multiplier = 2.f * std::abs(rho / policy.step);
  const float c = std::clamp((multiplier - 1.f) / a, 0.f, .99f);
  S.noalias() += c * q * q.transpose();
  policy.inflation = c;
}
template<class M>
void write(std::ostream& out, const Eigen::MatrixBase<M>& values) {
  for (Eigen::Index i = 0; i < values.rows(); ++i)
    for (Eigen::Index j = 0; j < values.cols(); ++j) {
      if (i || j) out << ';';
      out << values(i,j);
    }
}
template<class K, class V, class S>
void gain(const Eigen::MatrixBase<K>& k, const Eigen::MatrixBase<V>& innovation,
          const Eigen::MatrixBase<S>& covariance) {
  if (!trace || !trace.is_open() || k.rows() - 7 != 16) return;
  trace << frame << ',';
  write(trace, k.topRows(16));
  trace << ',';
  write(trace, innovation);
  trace << ',';
  write(trace, covariance);
  trace << '\n';
}
}
