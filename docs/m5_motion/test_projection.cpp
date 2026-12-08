#include "../p64_r3_q11_r5_t13_tunnel_failure_prevention/instrument.hpp"
#include <kkl/alg/unscented_kalman_filter.hpp>
#include "subspace.hpp"
#include <cassert>
#include <iostream>

struct System {
  Eigen::VectorXf h(const Eigen::VectorXf& x) const {
    Eigen::VectorXf result(7);
    result<<x.head(3),x.segment(6,4).normalized();
    return result;
  }
};

int main() {
  motion::Information batch;
  for(int i=0;i<320;++i){
    motion::Mat6 sample=motion::Mat6::Identity();
    sample(4,4)=0;
    sample(5,5)=0;
    batch.add(i,sample);
  }
  const auto space=motion::describe(batch);
  assert(space.rank==4);
  assert(motion::describe(motion::Information{}).rank==0);
  motion::Information uneven;
  uneven.count={160,160};
  uneven.split[0]=160*motion::Mat6::Identity();
  uneven.split[1]=uneven.split[0];
  uneven.split[0](0,0)=16000;
  uneven.split[0](5,5)=0;
  assert(motion::describe(uneven).rank==5);
  Eigen::MatrixXf P=Eigen::MatrixXf::Identity(16,16)*.01f;
  P(0,3)=P(3,0)=.004f;
  P(1,11)=P(11,1)=.003f;
  Eigen::VectorXf state=Eigen::VectorXf::Zero(16);
  state(6)=1;
  Eigen::MatrixXf R=Eigen::MatrixXf::Identity(7,7)*.001f;
  R.topLeftCorner(3,3)*=10;
  using UKF=kkl::alg::UnscentedKalmanFilterX<float,System>;
  UKF a(System{},16,6,7,P,R,state,P),b(System{},16,6,7,P,R,state,P);
  Eigen::VectorXf y=System{}.h(state);
  y(0)=.3f;
  y(1)=.2f;
  y(2)=50.f;
  const auto B=motion::tangent(Eigen::Quaterniond::Identity()).cast<float>().eval();
  const Eigen::MatrixXf L=B.topRows<2>();
  Eigen::Matrix2f change;
  change<<0.,-1.,1.,0.;
  a.correct(y,L);
  b.correct(y,change*L);
  assert((a.getMean()-b.getMean()).norm()<1e-6f);
  assert((a.getCov()-b.getCov()).norm()<1e-6f);
  assert(std::abs(a.getMean()(3))>.01f && std::abs(a.getMean()(11))>.01f);
  assert(std::abs(a.getMean()(2))<1e-7f);
  assert(Eigen::LLT<Eigen::MatrixXf>(a.getCov()).info()==Eigen::Success);
  std::cout<<"zero/reduced-rank classification, basis invariance, missing-axis rejection, state cross-gain and SPD PASS\n";
}
