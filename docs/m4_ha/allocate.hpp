#pragma once
#include "basis.hpp"
#include <random>
#include <algorithm>
namespace alloc81 {
using namespace wp;
struct Source {size_t id;Row6 j;double w,h,score;};
static std::vector<unsigned char> use;
static std::mt19937 rng(7);
static void allocate(const BIEVRMap& map,const Pointcloud& src,const Transform& seed,double huber) {
 auto start=std::chrono::steady_clock::now();
 bool dir=getenv("DIRECTION")!=nullptr;
 IterationTrace t;t.pose=seed;
 use.assign(src.size(),0);
 std::vector<Source> rows;rows.reserve(src.size());
 uint64_t pool=0;
 for(size_t i=0;i<src.size();++i){
   Point p=seed.linear()*src[i]+seed.translation();
   size_t k=map.hashIndex(p);
   auto v=map.getVoxel(k);if(!v&&map.nearestVoxel(p,k))v=map.getVoxel(k);
   if(!v)continue;
   Point a=v->T_C_W_*p;
   double s=map.inv_px_size,h,u,g;
   if(!sampleValueAndGradient(v,s*a.x(),s*a.y(),h,u,g))continue;
   const E3 R=v->T_C_W_.linear()*seed.linear();
   Eigen::Matrix<double,3,6> J;J<<-R*skew(src[i]),R;
   const double r=std::abs(a.z()),w=r<=huber?1.:huber/r;
   const Matrix66 info=w*J.row(2).transpose()*J.row(2);
   t.H+=info;++t.count;if(!(i&1)){t.group_a+=info;++t.a_count;}
   rows.push_back({i,J.row(2),w,h,0});
   pool=(pool^(i+1))*1099511628211ULL;
 }
 auto q=m2native::qualify(t,src.size());
 double sum=0,kept=0,err=0;size_t budget=0,nonzero=0;
 Vector6 l=Vector6::Zero();
 if(q.single()){
   auto P=projector(t,q);
   Eigen::Index idx;P.diagonal().maxCoeff(&idx);
   l=P.col(idx).normalized();
   Vector6 x=D(seed.linear())*l;
   for(auto& a:rows){
     double g=a.j.dot(x);a.score=a.w*g*g;sum+=a.score;
   }
   err=std::abs(sum-x.dot(t.H*x));
   if(!std::isfinite(err)||err>1e-8*std::max(1.,sum))throw std::runtime_error("information");
   budget=rows.size()/2;
   if(dir)std::nth_element(rows.begin(),rows.begin()+budget,rows.end(),[](const Source&a,const Source&b){
     return a.score==b.score?a.id<b.id:a.score>b.score;
   });
   else std::shuffle(rows.begin(),rows.end(),rng);
   for(size_t j=0;j<budget;++j){
     auto& a=rows[j];if(use[a.id])throw std::runtime_error("duplicate");
     use[a.id]=1;kept+=a.score;nonzero+=a.h!=0.;
   }
 }
 double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 static std::ofstream out(getenv("ALLOC_LOG"));
 static bool header=true;
 if(header){out<<"directional,state,poolhash,support,budget,nonzero,total,kept,err,alloc_ms,wx,wy,wz,dx,dy,dz\n"<<std::setprecision(17);header=false;}
 out<<dir<<','<<q.state<<','<<pool<<','<<t.count<<','<<budget<<','<<nonzero<<','<<sum<<','<<kept<<','<<err<<','<<ms;
 for(int i=0;i<6;++i)out<<','<<l[i];
 out<<'\n';
}
}
