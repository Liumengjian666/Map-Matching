#include <bievr_lio/bievr_map.h>
#include <tbb/global_control.h>
#include <set>
#include <fstream>
#include <iostream>
using namespace bievr;
int main(int argc,char**argv){
 tbb::global_control cap(tbb::global_control::max_allowed_parallelism,8);
 BIEVRMap::Config c;c.weighted=c.smooth=true;c.max_size=1500000;
 BIEVRMap map(c);std::set<size_t> keys;
 int n,frames=0;long total=0;
 while(std::cin.read((char*)&n,4)){
  if(n<=0||n>500000)return 2;
  Eigen::Matrix<double,4,-1> a(4,n);
  if(!std::cin.read((char*)a.data(),32*n)||!a.allFinite())return 3;
  Pointcloud p;p.resize(n);p.data()=a.topRows(3);
  std::vector<double> r(n);
  for(int j=0;j<n;j++){keys.insert(map.hashIndex(p[j]));r[j]=a(3,j);}
  if(!map.integratePoints(p,&r)||map.size()!=keys.size())return 4;
  frames++;total+=n;
 }
 if(frames!=std::stoi(argv[2]))return 5;
 std::ofstream o(argv[1],std::ios::binary);int observed=0;
 auto put=[&](auto &x){o.write((const char*)&x,sizeof(x));};
 for(auto k:keys)if(auto v=map.getVoxel(k)){
  observed++;put(k);put(v->num_points_);put(v->mean_img_dist_);
  o.write((const char*)v->sum_.data(),24);
  o.write((const char*)v->T_C_W_.matrix().data(),128);
  int h=v->bump_img_.rows(),w=v->bump_img_.cols();put(h);put(w);
  for(auto a:{&v->bump_img_,&v->bump_smoothed_,&v->bump_weights_}){
   if(!a->allFinite())return 6;
   o.write((const char*)a->data(),4*h*w);
  }
 }
 o.close();std::cout<<frames<<" "<<total<<" "<<keys.size()<<" "<<observed<<std::endl;
 return !(o&&observed);
}
