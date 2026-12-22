#pragma once
#include "basis.hpp"

#include <algorithm>
namespace gate82 {
using namespace wp;
static bool enabled=false;
static void allocate(const BIEVRMap& map,const Pointcloud& src,const Transform& seed,double huber) {
 auto start=std::chrono::steady_clock::now();

 IterationTrace t;t.pose=seed;

 size_t nonzero=0;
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
   nonzero+=h!=0.;
   pool=(pool^(i+1))*1099511628211ULL;
 }
 auto q=m2native::qualify(t,src.size());
 enabled=q.single();
 double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 static std::ofstream out(getenv("ALLOC_LOG"));
 static bool header=true;
 if(header){out<<"state,poolhash,support,enabled,nonzero,gate_ms\n"<<std::setprecision(17);header=false;}
 out<<q.state<<','<<pool<<','<<t.count<<','<<enabled<<','<<(enabled?nonzero:0)<<','<<ms<<'\n';
}
}
