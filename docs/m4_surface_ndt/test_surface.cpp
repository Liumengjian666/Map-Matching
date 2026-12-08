#include <iomanip>
#include <iostream>
#include "surface.hpp"

int main() {
  using namespace surface;
  std::cout<<"case,axis,analytic,finite_difference,absolute_error,tolerance,pass\n"<<std::setprecision(16);
  bool passed=true;
  auto record=[&](const char* name,int k,double analytic,double numeric,double tol) {
    const double error=std::abs(analytic-numeric);
    const bool pass=error<=tol;
    passed&=pass;
    std::cout<<name<<','<<k<<','<<analytic<<','<<numeric<<','<<error<<','<<tol<<','<<pass<<'\n';
  };
  const auto exact_reward=[](double d){return -std::exp(-.23*d);};
  const Kernel kernel{1.,.46};
  const M Q=(V(4,7,25)).asDiagonal();
  const M Qt=(V(4,7,0)).asDiagonal();
  const T seed(Eigen::Quaterniond(Eigen::AngleAxisd(.35,V(.2,.6,1.).normalized())),V(.2,-.1,.15));
  const V p(.58,.47,.40);
  const V x=seed*p;
  J36 jac;
  jac<<seed.linear(),-seed.linear()*bievr::skew(p)/5.;
  for(int mode=0;mode<3;++mode) {
    bievr::Voxel chart;
    chart.T_C_W_=T::Identity();
    chart.bump_weights_.setOnes(30,30);
    chart.bump_smoothed_.resize(30,30);
    for(int j=0;j<30;++j)for(int i=0;i<30;++i) {
      const double u=.05*i,v=.05*j;
      chart.bump_smoothed_(j,i)=mode==0?0.:mode==1?.12*u+.05*v:.12*u+.05*v+.2*u*v+.3*v*v;
    }
    Fine h;
    if(!height(chart,20,x,h)) return 2;
    double author,d_u,d_v;
    bievr::sampleValueAndGradient(&chart,x.x()*20,x.y()*20,author,d_u,d_v);
    record("author_value",mode,h.residual,x.z()-author,1e-12);
    const double cd_error=(h.gradient-V(-20*d_u,-20*d_v,1)).norm();
    if(mode<2) {
      const double max_height=chart.bump_smoothed_.cwiseAbs().maxCoeff();
      // Difference of two rounded-sample gradient stencils, converted to metres.
      const double quantization_bound=2*std::sqrt(2.)*std::numeric_limits<float>::epsilon()*max_height*20;
      record("author_center_difference_flat_or_affine",mode,0,cd_error,quantization_bound+1e-12);
    }
    else std::cout<<"author_center_difference_curved_diagnostic,"<<mode<<",0,"<<cd_error<<','<<cd_error<<",,\n";
    if(mode==0) {
      record("distance_reduces_to_native",mode,x.dot(Qt*x)+25*h.residual*h.residual,x.dot(Q*x),1e-13);
      record("reward_reduces_to_native",mode,kernel.reward(x.dot(Qt*x)+25*h.residual*h.residual),
             kernel.reward(x.dot(Q*x)),1e-13);
    }
    const double distance=x.dot(Qt*x)+25*h.residual*h.residual;
    const V6 grad=.46*std::exp(-.23*distance)*jac.transpose()*(Qt*x+25*h.residual*h.gradient);
    auto cost=[&](const V6& d){
      const V moved=step(seed,d)*p;
      Fine sample;
      if(!height(chart,20,moved,sample)) throw std::runtime_error("Crossed raster support unexpectedly");
      return exact_reward(moved.dot(Qt*moved)+25*sample.residual*sample.residual);
    };
    for(int k=0;k<6;++k) {
      const V6 d=1e-6*V6::Unit(k);
      record("objective_se3",6*mode+k,grad(k),(cost(d)-cost(-d))/2e-6,1e-7);
    }
    chart.bump_weights_.setZero();
    record("no_pixel_support",mode,false,height(chart,20,x,h),0);
  }
  return passed?0:1;
}
