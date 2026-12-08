#include "admission.hpp"
#include <cassert>

int main() {
  using Eigen::Matrix4f; using Eigen::MatrixXf;
  const Matrix4f pose=Matrix4f::Identity();
  Matrix4f jump=pose; jump(0,3)=1.f;
  Matrix4f rotate=pose;
  rotate.topLeftCorner<3,3>()=Eigen::AngleAxisf(.5f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  const MatrixXf stiff=MatrixXf::Zero(16,16),wide=MatrixXf::Identity(16,16)*.10f;
  assert(frontend::innovation(pose,pose,stiff)==0.);
  assert(frontend::innovation(pose,jump,stiff)>frontend::chi2_6_99);
  assert(frontend::innovation(pose,jump,wide)<frontend::chi2_6_99);
  assert(frontend::innovation(pose,rotate,stiff)>frontend::chi2_6_99);
  assert(!std::isfinite(frontend::innovation(pose,jump,-wide)));
}
