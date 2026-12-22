#include "bridge.h"
#include <bievr_lio/ls_optimizer.h>
#include <bievr_lio/preprocess.h>
#include <tbb/global_control.h>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <filesystem>
#include <iostream>
using namespace bievr;
using namespace Eigen;
using Clk=std::chrono::steady_clock;
#include <random>
#include <set>
#include "unordered_dense/unordered_dense.h"
#include "structs.h"
struct Score {double mean_img_dist_;};
struct Compact{
 BIEVRMap grid{BIEVRMap::Config{}};
 ankerl::unordered_dense::map<size_t,Score> scores;
 size_t hashIndex(const Point& p)const{return grid.hashIndex(p);}
 const Score* getVoxel(size_t k)const{
  auto it=scores.find(k);return it==scores.end()?nullptr:&it->second;
 }
};
static Compact index83;
static std::ofstream trace;
static std::string arm;
void build9(const float*,int,int,bool,const char*);
Receipt align9(const float*,int,int,const float*,float*);
void build8(const float*p,int n,int stride,bool split,const char* dir){
 static tbb::global_control cap(tbb::global_control::max_allowed_parallelism,8);
 build9(p,n,stride,split,dir);
 arm=getenv("ARM83");
 if(arm!="Full"){
  std::ifstream in(getenv("HEIGHT"),std::ios::binary);
  if(!in)throw std::runtime_error("map");
  auto read=[&](auto& x){in.read((char*)&x,sizeof x);};
  while(in.peek()!=EOF){
   size_t k;decltype(Voxel::num_points_) count;Score score;
   read(k);read(count);read(score.mean_img_dist_);
   in.seekg(152,std::ios::cur);
   int h,w;read(h);read(w);
   if(!in||h<1||w<1||h>100||w>100||!index83.scores.emplace(k,score).second)
    throw std::runtime_error("bad snapshot");
   in.seekg(12*h*w,std::ios::cur);
  }
 }
 trace.open(std::filesystem::path(dir)/"detail.csv");
 trace<<"charts,source_n,chosen,anchors,id_hash,budget_ms,random_ms,copy_ms,select_ms,solver_ms,tx,ty,tz\n"<<std::setprecision(17);
}
static void select83(const Compact& map,const bievr::Transform& T_W_L,const Pointcloud& points_raw,
                     std::vector<size_t>& ids,std::vector<size_t>& anchors){
 size_t n_samples=300;
 if(points_raw.size()<=n_samples)throw std::runtime_error("small input");
#include "select.h"
 ids=std::move(informed_indices);
 for(auto& v:voxel_scores)anchors.push_back(v.idx);
 for(size_t j=n_select;j<voxel_scores.size();++j)ids.push_back(voxel_scores[j].idx);
}
Receipt align8(const float*p,int n,int stride,const float*init,float*out){
 bool fixed=arm=="both",random=arm=="Random"||(fixed&&getenv("OMIT_TANGENT"));
 auto t=Clk::now(),s=t,u=t,v=t;
 std::vector<float> pool;
 size_t chosen=n,base=0;
 uint64_t hash=0;
 if(arm!="Full"){
  Pointcloud src;src.resize(n);
  for(int j=0;j<n;j++)src[j]=Map<const Vector3f>(p+j*stride).cast<double>();
  bievr::Transform seed(Map<const Matrix4f>(init).cast<double>());
  std::vector<size_t> ids,anchors;
  select83(index83,seed,src,ids,anchors);
  chosen=ids.size();base=anchors.size();
  s=Clk::now();
  if(fixed){
   std::set<std::array<float,3>> unique;
   for(int j=0;j<n;j++)unique.insert({p[j*stride],p[j*stride+1],p[j*stride+2]});
   if(unique.size()!=size_t(n))throw std::runtime_error("ambiguous input");
   hash=1469598103934665603ULL;
   for(auto j:ids){
    Vector3d x=src[j];
    auto ptr=(const unsigned char*)x.data();
    for(int h=0;h<24;h++)hash=(hash^ptr[h])*1099511628211ULL;
   }
  }
  if(random){
   std::vector<char> used(n);
   for(auto j:anchors)used[j]=1;
   std::vector<size_t> rest;rest.reserve(n-base);
   for(int j=0;j<n;j++)if(!used[j])rest.push_back(j);
   std::shuffle(rest.begin(),rest.end(),std::mt19937(7));
   ids=anchors;
   ids.insert(ids.end(),rest.begin(),rest.begin()+chosen-base);
  }
  if(fixed){
   std::set<size_t> check(ids.begin(),ids.end());
   if(check.size()!=chosen)throw std::runtime_error("duplicate");
   for(auto j:anchors)if(!check.count(j))throw std::runtime_error("anchor");
  }
  u=Clk::now();
  pool.reserve(chosen*3);
  for(auto j:ids)pool.insert(pool.end(),p+j*stride,p+j*stride+3);
  p=pool.data();stride=3;
 }
 v=Clk::now();
 auto a=align9(p,chosen,stride,init,out);
 auto end=Clk::now();
 auto ms=[](auto x,auto y){return std::chrono::duration<double,std::milli>(y-x).count();};
 trace<<index83.scores.size()<<','<<n<<','<<chosen<<','<<base<<','<<hash<<','<<ms(t,s)<<','<<ms(s,u)<<','<<ms(u,v)<<','<<ms(t,v)<<','<<ms(v,end)<<','<<out[12]<<','<<out[13]<<','<<out[14]<<'\n';
 return a;
}
