#include "strong_ndt.hpp"
#include <pcl/io/pcd_io.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace t3;
Cloud::Ptr load(const std::string& path) {
 Cloud::Ptr p(new Cloud);if(pcl::io::loadPCDFile(path,*p)<0||p->empty())throw std::runtime_error(path);return p;
}
int main(int argc,char** argv){
 if(argc!=4){std::cerr<<"profile_tool MAP CASES GRID\n";return 2;}
 try {
  Native ndt(load(argv[1]),std::stof(argv[3]));
  std::ifstream in(argv[2]);std::string id, file, input, arm, prior;
  Cloud::Ptr scan,full,thin,c5;
  std::string c5_file;
  std::cout<<std::setprecision(17);
  while(in>>id>>file>>arm>>input){
   V6 x;Eigen::Vector3d axis;double u;
   for(int i=0;i<6;++i)in>>x(i);
   for(int i=0;i<3;++i)in>>axis(i);
   in>>u;
   if(!in||!axis.allFinite()||axis.norm()<1e-6)throw std::runtime_error("invalid case");
   axis.normalize();
   if(file!=prior){scan=load(file);full=voxel(scan,.10);thin=voxel(scan,.20);prior=file;}
   const auto L=strong(axis);auto P=full;
   auto stamp=Time::now();
   std::vector<double> weights;
   if(arm=="C1")P=thin;
   else if(arm=="C5"||arm=="C5S") {
     if(c5_file!=file+arm){
       c5=ndt.select(*full,x,L,weak(axis),.25,arm=="C5S");c5_file=file+arm;
       pcl::io::savePCDFileBinary(std::string(argv[2])+"."+id+".pcd",*c5);
     }
     P=c5;
   }
   else if(input!="-"){
    P.reset(new Cloud);
    std::ifstream pcs(input);int i;double weight;
    while(pcs>>i>>weight){P->push_back(full->at(i));weights.push_back(weight);}
    const double mass=std::accumulate(weights.begin(),weights.end(),0.);
    if(!(mass>0))throw std::runtime_error("invalid weight mass");
    for(auto& z:weights)z/=mass;
    if(arm!="C3"&&arm!="C4")weights.clear();
    if(!pcs.eof())throw std::runtime_error("invalid selection");
   }
   if(P->size()<8)throw std::runtime_error("not enough points");
   auto prep=seconds(stamp);stamp=Time::now();
   ndt.setInputSource(P);ndt.setWeights(std::move(weights));
   const V6 c=x+weak(axis)*u;
   auto r=ndt.profile(c,L);
   const V6 final=c+L*r.delta;
   const auto H=L.transpose()*r.e.h*L;
   const auto ev=Eigen::SelfAdjointEigenSolver<M5>(H,Eigen::EigenvaluesOnly).eigenvalues();
   std::cout<<id<<' '<<P->size()<<' '<<r.e.cost<<' '<<r.kkt<<' '<<r.steps<<' '<<r.calls<<' '<<ev(0)<<' '
            <<prep<<' '<<seconds(stamp)<<' '<<r.delta.transpose()<<' '<<final.transpose()<<'\n';
  }
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
