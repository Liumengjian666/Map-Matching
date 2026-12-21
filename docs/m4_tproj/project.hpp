#pragma once
#include <bievr_lio/ls_optimizer.h>
#include <Eigen/Eigenvalues>
#include <fstream>
#include <iomanip>
#include <cstring>
#include <string_view>
#include <chrono>
namespace bievr {
struct IterationTrace {
 Matrix66 H=Matrix66::Zero(),group_a=Matrix66::Zero();
 Transform pose;size_t count=0,a_count=0;
};
}
#include "qualify.hpp"
namespace wp {
using namespace bievr;
using E3=Eigen::Matrix3d;
inline Matrix66 D(const E3& R,bool inv=false){
 Matrix66 d=Matrix66::Zero();
 E3 a=R;if(!inv)a.transposeInPlace();
 d.topLeftCorner<3,3>()=a*(inv?5.:.2);
 d.bottomRightCorner<3,3>()=a;return d;
}
inline Matrix66 projector(const IterationTrace& t,const m2native::Direction& q){
 Matrix66 P=Matrix66::Zero();
 if(!q.single()&&std::string_view(q.state)!="DEGENERATE_MULTI")return P;
 const auto d=D(t.pose.linear());
 const Matrix66 h=d.transpose()*(.5*(t.H+t.H.transpose()))*d;
 Eigen::SelfAdjointEigenSolver<E3> es(h.topLeftCorner<3,3>());
 auto v=es.eigenvalues();
 for(int i=0;i<3;i++)v[i]=v[i]>1e-10*std::max(1.,h.norm())?1./v[i]:0.;
 E3 A=-es.eigenvectors()*v.asDiagonal()*es.eigenvectors().transpose()*h.topRightCorner<3,3>();
 for(int j=0;j<q.s.weak;j++){
  Vector6 z;z<<A*q.s.axes.col(j),q.s.axes.col(j);
  Vector6 x=z-P*z;x.normalize();P+=x*x.transpose();
 }
 if(!P.allFinite()||(P*P-P).norm()>1e-7)throw std::runtime_error("invalid projector");
 return P;
}
inline Matrix66 local(const Matrix66& P,const E3& R){return D(R)*P*D(R,true);}
struct State{
 Matrix66 P=Matrix66::Zero();bool active=false;
 int changed=0;size_t count=0;double ms=0;uint64_t hash=0;
 const char *label="UNKNOWN";Eigen::Vector3d spectrum=Eigen::Vector3d::Zero();
 void init(const BIEVRMap& map,const Pointcloud& src,const Transform& seed,double huber,bool audit){
  auto now=std::chrono::steady_clock::now();
  IterationTrace t;t.pose=seed;
  std::vector<Row6,Eigen::aligned_allocator<Row6>> tang(src.size());
  for(size_t i=0;i<src.size();++i){
   Point w=seed*src[i];auto k=map.hashIndex(w);
   auto v=map.getVoxel(k);if(!v&&map.nearestVoxel(w,k))v=map.getVoxel(k);
   if(!v)continue;
   Point a=v->T_C_W_*w;double s=map.inv_px_size,h,u,g;
   if(!sampleValueAndGradient(v,s*a.x(),s*a.y(),h,u,g))continue;
   const E3 R=v->T_C_W_.linear()*seed.linear();
   Eigen::Matrix<double,3,6> J;J<<-R*skew(src[i]),R;
   const double r=std::abs(a.z()-h),weight=r<=huber?1.:huber/r;
   const Matrix66 info=weight*J.row(2).transpose()*J.row(2);
   t.H+=info;++t.count;if(!(i&1)){t.group_a+=info;++t.a_count;}
   tang[t.count-1]=-s*(u*J.row(0)+g*J.row(1));
  }
  auto q=m2native::qualify(t,src.size());
  label=q.state;spectrum=q.s.value;count=t.count;
  P=projector(t,q);active=P.trace()>.5;
  auto l=local(P,seed.linear());
  changed=0;if(active)for(size_t j=0;j<count;++j)changed+=(tang[j]*l).squaredNorm()>1e-24;
  hash=14695981039346656037ULL;
  if(audit)for(size_t j=0;j<src.size()*3;j++){
   uint64_t a;std::memcpy(&a,src.data().data()+j,8);hash=(hash^a)*1099511628211ULL;
  }
  ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-now).count();
 }
};
}
