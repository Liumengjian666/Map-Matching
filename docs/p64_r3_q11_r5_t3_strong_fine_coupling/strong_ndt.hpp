#pragma once

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <map>
#include <numeric>
#include <random>

namespace t3 {
using Point=pcl::PointXYZI;
using Cloud=pcl::PointCloud<Point>;
using Pose=Eigen::Matrix4f;
using V6=Eigen::Matrix<double,6,1>;
using M6=Eigen::Matrix<double,6,6>;
using V5=Eigen::Matrix<double,5,1>;
using M5=Eigen::Matrix<double,5,5>;
using L5=Eigen::Matrix<double,6,5>;
using Time=std::chrono::steady_clock;
inline double seconds(Time::time_point t){return std::chrono::duration<double>(Time::now()-t).count();}

inline V6 chart(const Pose& t){
  V6 v;
  v.head<3>()=t.block<3,1>(0,3).cast<double>();
  v.tail<3>()=t.block<3,3>(0,0).cast<double>().eulerAngles(0,1,2);
  return v;
}

inline L5 strong(const Eigen::Vector3d& axis){
  const Eigen::Vector3d a=axis.unitOrthogonal(), b=axis.cross(a);
  L5 P=L5::Zero();
  P.block<3,1>(0,0)=a;
  P.block<3,1>(0,1)=b;
  P.block<3,3>(3,2)=Eigen::Matrix3d::Identity()/5.;
  return P;
}

inline V6 weak(const Eigen::Vector3d& a) {
  V6 w=V6::Zero();w.head<3>()=a;return w;
}

inline Cloud::Ptr voxel(Cloud::ConstPtr cloud,float size){
  pcl::VoxelGrid<Point> v;v.setInputCloud(cloud);v.setLeafSize(size,size,size);
  Cloud::Ptr out(new Cloud);v.filter(*out);return out;
}

struct Evaluation {double cost; V6 g; M6 h;};
struct Profile {V5 delta; Evaluation e; unsigned steps,calls;double kkt;};

class Native : public pclomp::NormalDistributionsTransform<Point,Point>{
public:
 explicit Native(Cloud::ConstPtr map,float grid=1.f) {
   setResolution(grid);setTransformationEpsilon(.01);setNumThreads(1);
   setNeighborhoodSearchMethod(pclomp::DIRECT7);setInputTarget(map);
   const double a=10*(1-outlier_ratio_),b=outlier_ratio_/std::pow(grid,3);
   gauss_d3_=-std::log(b);gauss_d1_=-std::log(a+b)-gauss_d3_;
   gauss_d2_=-2*std::log((-std::log(a*std::exp(-.5)+b)-gauss_d3_)/gauss_d1_);
 }
 Pose transform(const V6& x) const {Pose t;convertTransform(x,t);return t;}
 void setWeights(std::vector<double> w){weights_=std::move(w);}
 Evaluation evaluate(V6 x,bool hessian=true){
   pcl::transformPointCloud(*input_,moved_,transform(x));
   Evaluation e;
   const double n=input_->size();
   if(!weights_.empty()){
     if(weights_.size()!=input_->size())throw std::runtime_error("source and weights differ");
     computeAngleDerivatives(x);
     std::vector<TargetGridLeafConstPtr> near;
     e.cost=0;e.g.setZero();e.h.setZero();
     for(std::size_t i=0;i<input_->size();++i){
       Eigen::Matrix<float,4,6> j=Eigen::Matrix<float,4,6>::Zero();
       Eigen::Matrix<float,24,6> k=Eigen::Matrix<float,24,6>::Zero();
       j.block<3,3>(0,0).setIdentity();
       Eigen::Vector3d local=input_->points[i].getVector3fMap().cast<double>();
       Eigen::Vector3d p=moved_[i].getVector3fMap().cast<double>();
       computePointDerivatives(local,j,k);
       V6 g=V6::Zero();M6 h=M6::Zero();double score=0;
       target_cells_.getNeighborhoodAtPoint7(moved_[i],near);
       for(const auto* leaf:near)
         score+=updateDerivatives(g,h,j,k,p-leaf->getMean(),leaf->getInverseCov(),hessian);
       const double weight=weights_[i];
       e.cost-=weight*score;e.g-=weight*g;e.h-=weight*h;
     }
     return e;
   }
   e.cost=-computeDerivatives(e.g,e.h,moved_,x,hessian)/n;
   e.g*=-1/n;e.h*=-1/n;return e;
 }
 Profile profile(const V6& center,const L5& P,V5 s=V5::Zero()) {
   const double radius=.12;
   Profile r{s,evaluate(center+P*s),0,1,0};
   for(unsigned j=0;j<10;++j){
     const M5 H=P.transpose()*r.e.h*P;
     const V5 g=P.transpose()*r.e.g;
     const double mu=Eigen::SelfAdjointEigenSolver<M5>(H,Eigen::EigenvaluesOnly).eigenvalues()(0);
     const M5 Hreg=H+std::max(0.,.02-mu)*M5::Identity();
     V5 step=Hreg.ldlt().solve(-g);
     if(!step.allFinite()||step.dot(g)>=0)step=-g;
     if(step.norm()>.05)step*=.05/step.norm();
     bool accepted=false;
     for(double a:{1.,.5,.25,.125,.0625}){
       const V5 v=(r.delta+a*step).cwiseMin(radius).cwiseMax(-radius);
       if((r.delta-v).norm()<2e-6)break;
       const auto eval=evaluate(center+P*v,false);++r.calls;
       if(eval.cost<r.e.cost-1e-10){
         r.delta=v;r.e=evaluate(center+P*v);++r.calls;++r.steps;accepted=true;break;
       }
     }
     if(!accepted)break;
   }
   const V5 q=r.delta-P.transpose()*r.e.g;
   r.kkt=(r.delta-q.cwiseMin(radius).cwiseMax(-radius)).norm();
   return r;
 }
 std::vector<Eigen::Matrix<double,25,1>,Eigen::aligned_allocator<Eigen::Matrix<double,25,1>>>
 features(const Cloud& p,const V6& x,const L5& S,const V6& w){
   using Feature=Eigen::Matrix<double,25,1>;
   Cloud transformed;
   pcl::transformPointCloud(p,transformed,transform(x));
   auto mutable_x=x;
   computeAngleDerivatives(mutable_x);
   std::vector<Feature,Eigen::aligned_allocator<Feature>> out;
   out.reserve(p.size());
   std::vector<TargetGridLeafConstPtr> neighbors;
   for(std::size_t i=0;i<p.size();++i){
     Eigen::Vector3d q=p[i].getVector3fMap().cast<double>();
     Eigen::Vector3d world=transformed[i].getVector3fMap().cast<double>();
     Eigen::Matrix<float,4,6> j=Eigen::Matrix<float,4,6>::Zero();
     Eigen::Matrix<float,24,6> h=Eigen::Matrix<float,24,6>::Zero();
     j.block<3,3>(0,0).setIdentity();
     computePointDerivatives(q,j,h);
     auto g=V6::Zero().eval();auto H=M6::Zero().eval();
     target_cells_.getNeighborhoodAtPoint7(transformed[i],neighbors);
     for(const auto* leaf:neighbors)
       updateDerivatives(g,H,j,h,world-leaf->getMean(),leaf->getInverseCov(),true);
     const M5 B=-S.transpose()*H*S;
     Feature f;f.head<5>()=-S.transpose()*g;f.tail<5>()=-S.transpose()*H*w;
     int k=5;
     for(int u=0;u<5;++u)for(int v=u;v<5;++v)f(k++)=B(u,v);
     out.push_back(f);
   }
   return out;
 }
 Cloud::Ptr select(const Cloud& p,const V6& x,const L5& S,const V6& w,double fraction,bool shuffled=false) {
   if(p.empty())return Cloud::Ptr(new Cloud);
   const auto f=features(p,x,S,w);
   using I=std::array<int,3>;
   std::map<I,std::vector<int>> groups;
   for(int i=0;i<int(p.size());++i){
     auto q=p[i].getVector3fMap()/2.f;
     groups[{int(std::floor(q.x())),int(std::floor(q.y())),int(std::floor(q.z()))}].push_back(i);
   }
   Cloud::Ptr chosen(new Cloud);
   std::mt19937 random(45101);
   for(const auto& group:groups){
     const auto& ids=group.second;
     auto mean=f[ids.front()]*0.;
     Eigen::Matrix<double,25,1> avg=mean;
     Eigen::Matrix<double,25,1> sq=mean;
     for(int i:ids){avg+=f[i];sq+=f[i].array().square().matrix();}
     avg/=ids.size();
     const auto scale=(sq.array()/ids.size()-avg.array().square()).max(1e-8).sqrt().inverse().eval();
     std::vector<int> remaining=ids;
     if(shuffled)std::shuffle(remaining.begin(),remaining.end(),random);
     Eigen::Matrix<double,25,1> residual=mean;
     const int k=std::max(1,int(std::round(fraction*ids.size())));
     for(int l=0;l<k;++l){
       // A bounded set of real representatives per step keeps this a lightweight heuristic.
       int best=l; double rank=1e100;
       for(int j=l;j<std::min(l+8,int(ids.size()));++j){
         const double cost=((residual+f[remaining[j]]-avg).array()*scale).matrix().squaredNorm();
         if(cost<rank){rank=cost;best=j;}
       }
       std::swap(remaining[l],remaining[best]);
       residual+=f[remaining[l]]-avg;
       chosen->push_back(p[remaining[l]]);
     }
   }
   return chosen;
 }
private:
 Cloud moved_;
 std::vector<double> weights_;
};
}
