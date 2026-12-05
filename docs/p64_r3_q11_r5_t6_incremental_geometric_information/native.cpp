#include <fstream>
#include <iomanip>
#include <iostream>
#include "recovery.hpp"

int main(int argc,char** argv){
 using namespace t3;
 if(argc!=7)return 2;
 Cloud::Ptr raw(new Cloud),map(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*map)<0||pcl::io::loadPCDFile(argv[2],*raw)<0)return 3;
 std::ifstream ctx(argv[3]);V6 reference;Eigen::Vector3d axis;double radius,sigma;
 for(int k=0;k<6;++k)ctx>>reference[k];
 for(int k=0;k<3;++k)ctx>>axis[k];
 ctx>>radius>>sigma;
 if(!ctx||axis.norm()<.9)return 3;
 axis.normalize();
 const auto W=weak(axis);const auto S=strong(axis);
 const auto source=voxel(raw,.10f);
 Native solver(map);
 solver.setInputSource(source);
 auto log=[&](const std::string& kind,double u,const V6& v,double score,double kkt){
   std::cout<<argv[4]<<','<<kind<<','<<u<<','<<score<<','<<kkt;
   for(int k=0;k<6;++k)std::cout<<','<<v[k];
   std::cout<<'\n';
 };
 const double historical=std::stod(argv[5]);
 const double injected=std::stod(argv[6]);
 auto start=Time::now();
 // Shared full native score with one common retained source and chart.
 const auto A=solver.profile(reference,S);
 const V6 a=reference+S*A.delta;
 std::vector<t4::Candidate> curve;
 const unsigned radius_steps=22;
 for(int i=-int(radius_steps);i<=int(radius_steps);++i){
   const double u=i*.10;
   V6 seed=a+u*W;
   const auto h=solver.profile(seed,S);
   curve.push_back({u,h.e.cost,h.kkt,seed+S*h.delta});
 }
 auto peaks=t4::modes(curve);
 const double use=std::abs(historical)>.5?historical:(peaks.size()>1?curve[peaks[1]].u:1.90);
 const auto B=solver.profile(a+use*W,S);
 const V6 b=a+use*W+S*B.delta;
 std::cout<<"frame,kind,u_m,ndt_cost,kkt,x,y,z,rx,ry,rz\n"<<std::setprecision(12);
 log("A",0,a,solver.evaluate(a,false).cost,A.kkt);
 log(std::abs(historical)>.5?"B_HISTORICAL":(peaks.size()>1?"B_NATURAL_PEAK":"B_CONTROLLED"),use,b,B.e.cost,B.kkt);
 for(const auto& h:curve)log("FULL_PROFILE",h.u,h.x,h.cost,h.kkt);
 for(int i=-4;i<=4;++i){
   double u=i*.03;
   const auto h=solver.profile(a+u*W,S);
   log("LOCAL_CONDITION",u,a+u*W+S*h.delta,h.e.cost,h.kkt);
 }
 // Candidate bank after a genuine initial-guess perturbation. Optimizer and
 // nominal proxy are geometry-only and no published reference enters here.
 Cloud aligned;solver.align(aligned,solver.transform(a+injected*W));
 const V6 shifted=chart(solver.getFinalTransformation());
 solver.setInputSource(t4::coarse_pool(source,solver,shifted,S,W,'S',45101));
 auto bank=t5::search(solver,shifted,S,W,radius,sigma,3);
 auto modes=t5::peaks(solver,shifted,S,W,bank);
 solver.setInputSource(source);
 for(const auto& h:modes)log("INJECTED_H3_MODE",W.dot(h.x-a),h.x,solver.evaluate(h.x,false).cost,h.kkt);
 for(const auto& h:bank.slots)log("INJECTED_H3_SLOT",W.dot(h.x-a),h.x,solver.evaluate(h.x,false).cost,h.kkt);
 std::cerr<<"profiles_s="<<seconds(start)<<" original_axis_error_m="<<W.dot(shifted-a)<<" actual_radius_m="<<bank.radius<<'\n';
}
