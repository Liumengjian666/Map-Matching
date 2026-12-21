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
static std::unique_ptr<BIEVRMap> frozen;
static std::ofstream trace;
extern int outer_iterations;
void build8(const float*,int,int,bool,const char* dir){
 static tbb::global_control cap(tbb::global_control::max_allowed_parallelism,8);
 frozen=std::make_unique<BIEVRMap>(BIEVRMap::Config{});
 std::ifstream in(getenv("HEIGHT"),std::ios::binary);
 if(!in)throw std::runtime_error("map");
 auto get=[&](auto& x){in.read((char*)&x,sizeof x);};
 while(in.peek()!=EOF){
  size_t k;Voxel v;get(k);get(v.num_points_);get(v.mean_img_dist_);
  in.read((char*)v.sum_.data(),24);in.read((char*)v.T_C_W_.matrix().data(),128);
  int h,w;get(h);get(w);
  if(!in||h<1||w<1||h>100||w>100)throw std::runtime_error("shape");
  for(auto a:{&v.bump_img_,&v.bump_smoothed_,&v.bump_weights_}){
   a->resize(h,w);in.read((char*)a->data(),4*h*w);
  }
  if(!in||!v.T_C_W_.matrix().allFinite())throw std::runtime_error("snapshot");
  v.observed_=true;frozen->importObservedVoxel(k,std::move(v));
 }
 trace.open(std::filesystem::path(dir)/"detail.csv");
 trace<<"on,charts,input,chosen,dense,id_hash,seed_hits,tangent,last_hits,end_hits,select_ms,check_ms,lm_ms,terminal_ms,iterations,tx,ty,tz\n"<<std::setprecision(17);
}
struct Check{int hits=0,tangent=0;};
Check inspect(const Pointcloud& cloud,const bievr::Transform& t){
 Check a;
 for(size_t i=0;i<cloud.size();i++){
  Point w=t*cloud[i];auto k=frozen->hashIndex(w);
  auto v=frozen->getVoxel(k);
  if(!v&&frozen->nearestVoxel(w,k))v=frozen->getVoxel(k);
  if(!v)continue;
  Point z=v->T_C_W_*w;
  double h,u,d;
  if(sampleValueAndGradient(v,z.x()*frozen->inv_px_size,z.y()*frozen->inv_px_size,h,u,d)){
   ++a.hits;a.tangent+=u*u+d*d>0;
  }
 }
 return a;
}
Receipt align8(const float*p,int n,int stride,const float*init,float*out){
 auto start=Clk::now();
 Pointcloud src,base,fine;src.resize(n);
 for(int j=0;j<n;j++)src[j]=Map<const Vector3f>(p+j*stride).cast<double>();
 bievr::Transform seed(Map<const Matrix4f>(init).cast<double>());
 sampleInformed(*frozen,seed,src,base,fine,.1,300);
 auto pool=fine+base;auto t=Clk::now();
 auto pre=inspect(pool,seed);
 uint64_t hash=1469598103934665603ULL;
 auto ptr=(const unsigned char*)pool.data().data();
 for(size_t j=0;j<24*pool.size();j++)hash=(hash^ptr[j])*1099511628211ULL;
 auto s=Clk::now();
 RegistrationConfig cfg;cfg.img_jacobian=getenv("OMIT_TANGENT")==nullptr;
 LsqRegistration solve(*frozen,pool,cfg);
 outer_iterations=0;
 auto fit=solve.computeTransformation(seed);
 Map<Matrix4f> m(out);m=fit.matrix().cast<float>();
 if(!m.allFinite())throw std::runtime_error("pose");
 auto end=Clk::now();
 auto post=inspect(pool,bievr::Transform(m.cast<double>()));
 auto finish=Clk::now();
 auto ms=[](auto a,auto b){return std::chrono::duration<double,std::milli>(b-a).count();};
 trace<<cfg.img_jacobian<<','<<frozen->size()<<','<<n<<','<<pool.size()<<','<<fine.size()<<','<<hash<<','<<pre.hits<<','<<pre.tangent<<','<<solve.numEffectivePoints()<<','<<post.hits<<','<<ms(start,t)<<','<<ms(t,s)<<','<<ms(s,end)<<','<<ms(end,finish)<<','<<outer_iterations<<','<<m(0,3)<<','<<m(1,3)<<','<<m(2,3)<<'\n';
 Receipt r{};r.hits=post.hits;r.it=outer_iterations;r.fine=fine.size();return r;
}
