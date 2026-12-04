#include <fstream>
#include <iomanip>
#include <iostream>
#include "bias_fine.hpp"

int main(int argc,char** argv){
 using namespace t3;
 if(argc!=4)return 2;
 Cloud::Ptr input(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*input)<0)return 3;
 FineMap map(argv[2]);
 std::ifstream f(argv[3]);V6 x;
 for(int k=0;k<6;++k)f>>x[k];
 if(!f)return 4;
 const Eigen::Matrix3d R=(Eigen::AngleAxisd(x[3],Eigen::Vector3d::UnitX())*
     Eigen::AngleAxisd(x[4],Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(x[5],Eigen::Vector3d::UnitZ())).toRotationMatrix();
 Pose pose=Pose::Identity();
 pose.block<3,3>(0,0)=R.cast<float>();
 pose.block<3,1>(0,3)=x.head<3>().cast<float>();
 const auto source=voxel(input,.20f);
 auto pairs=map.pairs(*source,pose);
 const auto first=geometry(*source,pose,pairs);
 std::cout<<"angle_deg,hits,original_ratio,rotated_ratio,absolute_axis_dot,gate_before,gate_after\n";
 for(double angle:{27.,46.,90.}){
   const Eigen::Matrix3d Q=Eigen::AngleAxisd(angle*std::acos(-1.)/180.,Eigen::Vector3d(.23,.51,.91).normalized()).toRotationMatrix();
   Pose transformed=pose;
   transformed.block<3,3>(0,0)=(Q*R).cast<float>();
   transformed.block<3,1>(0,3)=(Q*x.head<3>()).cast<float>();
   auto changed=pairs;
   for(auto& hit:changed){hit.q=Q*hit.q;hit.n=Q*hit.n;}
   const auto estimate=geometry(*source,transformed,changed);
   const double agreement=std::abs((Q*first.axis).dot(estimate.axis));
   const bool before=first.count>=250&&first.ratio<.05, after=estimate.count>=250&&estimate.ratio<.05;
   std::cout<<std::setprecision(12)<<angle<<','<<pairs.size()<<','<<first.ratio<<','<<estimate.ratio<<','<<agreement<<','<<before<<','<<after<<'\n';
   if(agreement<.99999||before!=after||std::abs(first.ratio-estimate.ratio)>1e-6)return 5;
 }
}
