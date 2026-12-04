#include <fstream>
#include <iomanip>
#include <iostream>
#include "bias_fine.hpp"

int main(int argc,char** argv){
 using namespace t3;
 if(argc!=7)return 2;
 Cloud::Ptr raw(new Cloud),target(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*target)<0||pcl::io::loadPCDFile(argv[2],*raw)<0)return 3;
 FineMap fine_map(argv[3]);
 Native solver(target);
 solver.setInputSource(voxel(raw,.10));
 auto fine=t4::fine_source(*raw);
 std::ifstream input(argv[4]);
 V6 center;Eigen::Vector3d axis;
 for(int i=0;i<6;++i)input>>center[i];
 for(int i=0;i<3;++i)input>>axis[i];
 if(!input||axis.norm()<.9)return 4;
 axis.normalize();
 const auto S=strong(axis);const auto W=weak(axis);
 const auto u=std::stod(argv[6]);
 const auto base=solver.profile(center,S);
 const V6 away=center+u*W;
 const auto alternate=solver.profile(away,S);
 const auto c=t4::compare(fine_map,solver,*fine,center+S*base.delta,away+S*alternate.delta);
 std::cout<<std::setprecision(10)<<argv[5]<<','<<u<<','<<base.e.cost<<','<<alternate.e.cost<<','<<base.kkt<<','<<alternate.kkt<<','
     <<c.common<<','<<c.detail<<','<<c.blocks<<','<<c.diff_blocks<<','<<c.all<<','<<c.fine<<','<<c.reliable<<','<<c.median_diff<<'\n';
}
