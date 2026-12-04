#include <fstream>
#include <iomanip>
#include "recovery.hpp"

using namespace t3;
int main(int argc,char** argv){
 if(argc!=5)return 2;
 Cloud::Ptr raw(new Cloud),map(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*map)<0||pcl::io::loadPCDFile(argv[2],*raw)<0)return 3;
 std::ifstream input(argv[3]);
 V6 center;Eigen::Vector3d axis;double radius,sigma;
 for(int k=0;k<6;++k)input>>center[k];
 for(int k=0;k<3;++k)input>>axis[k];
 input>>radius>>sigma;
 axis.normalize();
 const V6 w=weak(axis);const L5 S=strong(axis);
 Native solver(map);
 auto full=voxel(raw,.10);
 solver.setInputSource(t4::coarse_pool(full,solver,center,S,w,'S',45101));
 const auto baseline=t5::search(solver,center,S,w,radius,sigma,3);
 auto bank=baseline;
 const double reference=bank.slots[bank.slots.size()/2].cost;
 std::vector<std::pair<double,std::size_t>> options;
 for(std::size_t i=0;i+1<baseline.slots.size();++i){
   const auto& a=baseline.slots[i];const auto& b=baseline.slots[i+1];
   if(std::min(std::abs(a.u),std::abs(b.u))>=.70-1e-8&&std::max(a.cost,b.cost)<.90*reference)
     options.push_back({std::abs(a.cost-b.cost),i});
 }
 std::stable_sort(options.begin(),options.end());
 if(options.size()>4)options.resize(4);
 const auto now=Time::now();
 for(const auto& interval:options){
   const double u=baseline.slots[interval.second].u;
   for(double step:{.05,.10,.15}){
     const auto x=(center+(u+step)*w).eval();
     const auto p=solver.profile(x,S);
     bank.slots.push_back({u+step,p.e.cost,p.kkt,x+S*p.delta});
   }
 }
 std::sort(bank.slots.begin(),bank.slots.end(),[](const auto& l,const auto& r){return l.u<r.u;});
 const auto zero=std::find_if(bank.slots.begin(),bank.slots.end(),[](const auto& k){return k.u==0.;});
 if(zero==bank.slots.end())return 4;
 const auto center_index=std::distance(bank.slots.begin(),zero);
 std::vector<std::size_t> modes{std::size_t(center_index)},maxima;
 for(std::size_t i=1;i+1<bank.slots.size();++i){
   const auto& p=bank.slots[i];
   if(std::abs(p.u)>=.50&&p.cost<bank.slots[i-1].cost&&p.cost<bank.slots[i+1].cost&&p.cost<=.90*reference)
     maxima.push_back(i);
 }
 std::stable_sort(maxima.begin(),maxima.end(),[&](auto l,auto r){return bank.slots[l].cost<bank.slots[r].cost;});
 for(auto i:maxima)if(std::none_of(modes.begin(),modes.end(),[&](auto k){return std::abs(bank.slots[k].u-bank.slots[i].u)<.50-1e-8;}))
   modes.push_back(i);
 const auto before=t4::modes(baseline.slots);
 std::cout<<std::setprecision(10);
 for(auto k:modes){
   const auto& v=bank.slots[k];
   std::cout<<argv[4]<<','<<before.size()<<','<<modes.size()<<','<<options.size()*3<<','<<seconds(now)<<','
            <<v.u<<','<<v.cost<<','<<v.kkt<<'\n';
 }
}
