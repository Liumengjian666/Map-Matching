#pragma once
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include "strong_ndt.hpp"

namespace t3 {
struct Hit {
 int id;
 Eigen::Vector3d n,q;
 double r;
 bool detail;
};
struct FineStats {
 Eigen::Vector3d axis=Eigen::Vector3d::UnitX();
 double ratio=1.;
 unsigned count=0;
};
class FineMap {
 using Q=pcl::PointXYZINormal;
 pcl::PointCloud<Q>::Ptr map_;
 pcl::KdTreeFLANN<Q> tree_;
 public:
 explicit FineMap(const std::string& path) : map_(new pcl::PointCloud<Q>) {
   if(pcl::io::loadPCDFile(path,*map_)<0||map_->empty())throw std::runtime_error("cannot load fine map");
   tree_.setInputCloud(map_);
 }
 std::vector<Hit> pairs(const Cloud& scan,const Pose& t) {
   std::vector<Hit> hits;
   std::vector<int> near(1);
   std::vector<float> distance(1);
   for(int i=0;i<int(scan.size());++i) {
     const auto p=scan[i].getVector3fMap();
     const auto range=p.norm();
     if(range<.42||range>8.)continue;
     Eigen::Vector3f v=(t.block<3,3>(0,0)*p+t.block<3,1>(0,3)).eval();
     Q q;q.x=v.x();q.y=v.y();q.z=v.z();
     if(tree_.nearestKSearch(q,1,near,distance)!=1||distance[0]>.17*.17)continue;
     const auto& target=map_->points[near[0]];
     if(target.intensity<.5f)continue;
     const auto n=target.getNormalVector3fMap().cast<double>().eval();
     const auto p0=target.getVector3fMap().cast<double>().eval();
     const double r=n.dot(v.cast<double>()-p0);
     const double inc=std::abs(n.dot((v-t.block<3,1>(0,3)).cast<double>()))/range;
     if(inc<=.18||std::abs(r)>.14||distance[0]-r*r>.10*.10)continue;
     hits.push_back({i,n,p0,r,target.curvature>.5f});
   }
   return hits;
 }
};

inline FineStats geometry(const Cloud& scan, const Pose& t,const std::vector<Hit>& hits){
 FineStats r;r.count=hits.size();
 if(r.count<250)return r;
 M6 H=M6::Zero();
 for(const auto& h:hits){
   V6 J;
   J.head<3>()=h.n;
   J.tail<3>()=(t.block<3,3>(0,0)*scan[h.id].getVector3fMap()).cast<double>().cross(h.n)/5.;
   H.noalias()+=J*J.transpose();
 }
 auto Q=(H.block<3,3>(0,0)-H.block<3,3>(0,3)*(H.block<3,3>(3,3)+
        1e-10*Eigen::Matrix3d::Identity()).ldlt().solve(H.block<3,3>(3,0))).eval();
 Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(Q);
 if(eigen.info()!=Eigen::Success||eigen.eigenvalues().sum()<=0.)return r;
 r.ratio=std::max(0.,eigen.eigenvalues()[0]/eigen.eigenvalues().sum());
 r.axis=eigen.eigenvectors().col(0);
 if(r.axis.x()<0)r.axis=-r.axis;
 return r;
}

inline double cost(const Cloud& scan,Native& ndt,const V6& x,const std::vector<Hit>& hits){
 const auto t=ndt.transform(x);
 double total=0;
 for(const auto& h:hits){
   const Eigen::Vector3d p=(t.block<3,3>(0,0)*scan[h.id].getVector3fMap()+t.block<3,1>(0,3)).cast<double>();
   total+=std::min(.01,std::pow(h.n.dot(p-h.q),2));
 }
 return total/std::max<std::size_t>(1,hits.size());
}

inline V6 patch(const Cloud& scan,Native& ndt,V6 x,const std::vector<Hit>& hits,const Eigen::Vector3d& axis,bool full,bool bounded){
 const auto initial=x;
 const double c0=cost(scan,ndt,x,hits);
 const auto w=weak(axis);
 for(int iteration=0;iteration<5;++iteration){
   const auto t=ndt.transform(x);
   M6 H=M6::Zero();V6 g=V6::Zero();
   std::array<Eigen::Matrix3d,3> dr;
   for(int k=0;k<3;++k){
     V6 e=V6::Zero();e[3+k]=1e-4;
     dr[k]=(ndt.transform(x+e).block<3,3>(0,0)-ndt.transform(x-e).block<3,3>(0,0)).cast<double>()/.0002;
   }
   for(const auto& h:hits){
     const Eigen::Vector3d p=(t.block<3,3>(0,0)*scan[h.id].getVector3fMap()+t.block<3,1>(0,3)).cast<double>();
     const auto r=h.n.dot(p-h.q);
     if(std::abs(r)>=.1)continue;
     V6 J;J.head<3>()=h.n;
     // Convert the derivative of the native additive Euler rotation to this exact chart.
     const Eigen::Vector3d q=scan[h.id].getVector3fMap().cast<double>();
     for(int k=0;k<3;++k)J[3+k]=h.n.dot(dr[k]*q);
     g.noalias()+=J*r;H.noalias()+=J*J.transpose();
   }
   V6 d=V6::Zero();
   if(full||(bounded&&iteration==0))d=-(H+.001*M6::Identity()).ldlt().solve(g);
   else if(w.dot(H*w)>1e-8)d=-w*(w.dot(g)/w.dot(H*w));
   if(!d.allFinite()||d.norm()<1e-5)break;
   bool ok=false;
   for(double a:{1.,.5,.25,.125}){
     V6 v=x+a*d;
     V6 delta=v-initial;
     const double u=std::clamp(w.dot(delta),-.12,.12);
     v+=w*(u-w.dot(delta));
     if(bounded){
       auto yz=(delta.head<3>()-axis*(w.dot(delta))).eval();
       if(yz.norm()>.02)yz*=.02/yz.norm();
       v.head<3>()=initial.head<3>()+axis*u+yz;
       auto rot=delta.tail<3>().eval();
       const double tol=.2*std::acos(-1.)/180.;
       if(rot.norm()>tol)rot*=tol/rot.norm();
       v.tail<3>()=initial.tail<3>()+rot;
     }
     if(cost(scan,ndt,v,hits)<cost(scan,ndt,x,hits)-1e-9){x=v;ok=true;break;}
   }
   if(!ok)break;
 }
 return cost(scan,ndt,x,hits)<c0-1e-8?x:initial;
}

struct Decision {
 Pose coarse,fine;
 Eigen::Vector3d axis=Eigen::Vector3d::UnitX();
 double ratio=1.,selection=0.,coarse_s=0.,fine_s=0.;
 unsigned hits=0,retained=0,coarse_steps=0,finest=0;
 double weak_shift=0.,strong_shift=0.,same_u_cost_delta=0.;
 bool trigger=false,admitted=false;
};

inline Decision decide(Native& solver,FineMap& map,const Cloud::Ptr& raw,
                       const Cloud::Ptr& full,const Pose& base,const Pose& pred,const std::string& mode){
 Decision r;r.coarse=r.fine=base;
 const auto small=voxel(raw,.20f);
 const auto stats=geometry(*small,base,map.pairs(*small,base));
 r.ratio=stats.ratio;r.hits=stats.count;r.axis=stats.axis;
 r.trigger=r.ratio<.05 && stats.count>=250 && stats.axis.x()>.965;
 if(!r.trigger&&mode!="T3_G")return r;
 auto fine_source=voxel(raw,.035f);
 const auto S=strong(stats.axis);
 const auto axis=stats.axis;
 const auto W=weak(axis);
 const bool sparse=mode=="T3_E"||mode=="T3_F"||mode=="T3_ES";
 auto start=Time::now();
 auto pool=sparse?solver.select(*full,chart(base),S,W,.25,mode=="T3_ES"): (mode=="T3_D"?small:full);
 r.selection=seconds(start);r.retained=pool->size();
 start=Time::now();
 solver.setInputSource(pool);
 V6 initial=chart(mode=="T3_G"?pred:base);
 if(sparse){
   const auto strong=solver.profile(initial,S);
   initial+=S*strong.delta;
   r.coarse_steps=strong.steps;
 }else if(mode=="T3_D"){
   Cloud aligned;solver.align(aligned,base);
   if(solver.hasConverged()&&solver.getFinalTransformation().allFinite()){
     initial=chart(solver.getFinalTransformation());r.coarse_steps=solver.getFinalNumIteration();
   }
 }
 r.coarse_s=seconds(start);
 r.coarse=solver.transform(initial);
 start=Time::now();
 auto pairs=map.pairs(*fine_source,r.coarse);
 r.finest=pairs.size();
 if(pairs.size()<30)return r;
 if(mode=="T3_F"){
   const auto tail=map.pairs(*fine_source,solver.transform(initial+.12*W));
   const auto head=map.pairs(*fine_source,solver.transform(initial-.12*W));
   std::vector<int> seen(fine_source->size(),0);
   std::vector<bool> detail(fine_source->size(),false);
   for(const auto& h:head){++seen[h.id];detail[h.id]=detail[h.id]||h.detail;}
   for(const auto& h:tail){++seen[h.id];detail[h.id]=detail[h.id]||h.detail;}
   const auto common=[&](const auto& h){return seen[h.id]!=2||!detail[h.id]||std::abs(h.n.dot(axis))<.25;};
   auto filtered=pairs;
   filtered.erase(std::remove_if(filtered.begin(),filtered.end(),common),filtered.end());
   if(filtered.size()>=30)pairs=std::move(filtered);
   else return r;
 }
 const bool complete=mode=="T3_C"||mode=="T3_G";
 V6 refined=patch(*fine_source,solver,initial,pairs,axis,complete,mode=="T3_F");
 if(complete){
   // Classical ICP updates correspondences between local fits.
   for(int i=0;i<2;++i){
     const auto refreshed=map.pairs(*fine_source,solver.transform(refined));
     if(refreshed.size()<30)break;
     const auto next=patch(*fine_source,solver,refined,refreshed,axis,true,false);
     if((next-refined).norm()<1e-6)break;
     refined=next;
   }
 }
 const auto d=(refined-initial).eval();
 r.weak_shift=W.dot(d);r.strong_shift=(d.head<3>()-axis*r.weak_shift).norm();
 if(mode=="T3_F"){
   // Guard with the full strong objective at the same weak coordinate.
   solver.setInputSource(full);
   const V6 weak_center=initial+W*r.weak_shift;
   const auto comparison=solver.profile(weak_center,S);
   const V6 full_s=weak_center+S*comparison.delta;
   const V6 gap=refined-full_s;
   r.same_u_cost_delta=solver.evaluate(refined,false).cost-comparison.e.cost;
   if(gap.head<3>().norm()>.020||gap.tail<3>().norm()>.2*std::acos(-1.)/180.||r.same_u_cost_delta>.002)
     refined=full_s;
 }
 r.fine_s=seconds(start);
 r.fine=solver.transform(refined);
 r.admitted=(refined-initial).norm()>1e-6;
 return r;
}
}
