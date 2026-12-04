#pragma once
#include "bias_fine.hpp"

namespace t5 {
using namespace t3;
using Cell=t4::Cell;
struct Ray {int id;Eigen::Vector3d unit,origin;double range;};
inline std::vector<Ray> rays(const Cloud& input,double leaf=.10,const std::vector<Eigen::Vector3f>* origins=nullptr){
 std::map<Cell,int> cells;
 std::vector<Ray> out;
 for(int i=0;i<int(input.size());++i){
   const Eigen::Vector3d p=input[i].getVector3fMap().cast<double>();
   Eigen::Vector3d origin=Eigen::Vector3d::Zero();
   if(origins)origin=(*origins)[i].cast<double>();
   const Eigen::Vector3d ray=p-origin;
   const double r=ray.norm();
   if(!std::isfinite(r)||r<.42||r>8.)continue;
   if(cells.emplace(t4::cell(input,i,leaf),i).second)out.push_back({i,ray/r,origin,r});
 }
 return out;
}
struct Prediction {
 double depth=0,error=0,incidence=0,rough=0;
 Eigen::Vector3d n=Eigen::Vector3d::Zero(),p=Eigen::Vector3d::Zero();
 int support=0,status=0;
 bool valid() const {return status==1;}
};
class SurfaceIndex {
 using Q=pcl::PointXYZ;
 pcl::PointCloud<Q>::Ptr cloud_{new pcl::PointCloud<Q>};
 pcl::KdTreeFLANN<Q> tree_;
 double leaf_,fixed_support_;
 public:
 explicit SurfaceIndex(const std::string& path,double leaf=.035,double fixed_support=0.):leaf_(leaf),fixed_support_(fixed_support){
   if(pcl::io::loadPCDFile(path,*cloud_)<0||cloud_->empty())throw std::runtime_error("missing surface tile");
   tree_.setInputCloud(cloud_);
 }
 std::vector<Prediction> predict(const std::vector<Ray>& scan,const Pose& pose){
   std::vector<Prediction> results;results.reserve(scan.size());
   const Eigen::Matrix3d R=pose.block<3,3>(0,0).cast<double>();
   const Eigen::Vector3d translation=pose.block<3,1>(0,3).cast<double>();
   const double support_radius=fixed_support_>0?fixed_support_:std::max(.10,2.3*leaf_);
   std::vector<int> near;
   std::vector<float> distances;
   for(const auto& ray:scan){
     Prediction z;
     const Eigen::Vector3d origin=translation+R*ray.origin;
     const Eigen::Vector3d v=R*ray.unit;
     const Eigen::Vector3d hit=origin+ray.range*v;
     // Nearest observed map neighborhood proposes a surface. Finite measured
     // tangent support, not the infinite plane, determines its validity.
     Q query;query.getVector3fMap()=hit.cast<float>();
     tree_.nearestKSearch(query,1,near,distances);
     if(near.empty()||distances.front()>.23*.23){results.push_back(z);continue;}
     const auto center=(*cloud_)[near[0]];
     tree_.radiusSearch(center,support_radius,near,distances,fixed_support_>0?0:48);
     z.support=near.size();
     if(near.size()<8){results.push_back(z);continue;}
     Eigen::Vector3d q=Eigen::Vector3d::Zero();
     for(int k:near)q+=(*cloud_)[k].getVector3fMap().cast<double>();
     q/=near.size();
     Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
     for(int k:near){
       const Eigen::Vector3d d=(*cloud_)[k].getVector3fMap().cast<double>()-q;
       cov+=d*d.transpose();
     }
     Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e(cov/near.size());
     const auto eig=e.eigenvalues();
     if(e.info()!=Eigen::Success||eig[1]<.00015||eig[0]>.12*eig[1]){z.status=2;results.push_back(z);continue;}
     z.n=e.eigenvectors().col(0);
     const double cosine=z.n.dot(v);
     z.incidence=std::abs(cosine);z.rough=std::sqrt(std::max(0.,eig[0]));
     if(z.incidence<.25||z.rough>.025){z.status=2;results.push_back(z);continue;}
     z.depth=z.n.dot(q-origin)/cosine;z.error=ray.range-z.depth;
     z.p=origin+z.depth*v;
     if(z.depth<=0||std::abs(z.error)>.22){z.status=3;results.push_back(z);continue;}
     // Check occupied tangent sectors around the projected intersection.
     unsigned sectors=0;
     double nearest=std::numeric_limits<double>::infinity();
     const auto tangents=e.eigenvectors().rightCols<2>();
     for(int k:near){
       const Eigen::Vector3d rel=(*cloud_)[k].getVector3fMap().cast<double>()-z.p;
       if(std::abs(z.n.dot(rel))>std::max(.015,2.5*z.rough))continue;
       const Eigen::Vector2d t=tangents.transpose()*rel;
       nearest=std::min(nearest,t.norm());
       if(t.norm()<=support_radius)
         sectors|=1u<<((t[0]>=0?1:0)+(t[1]>=0?2:0));
     }
     if(__builtin_popcount(sectors)<3||nearest>std::max(.028,.8*leaf_)){z.status=4;results.push_back(z);continue;}
     // Possible closer obstruction on the local observed ray segment.
     bool occluded=false;
     if(z.depth-ray.range<.18&&z.depth-ray.range>.035){
       query.getVector3fMap()=(origin+(z.depth-.046)*v).cast<float>();
       tree_.nearestKSearch(query,1,near,distances);
       if(!near.empty()&&distances[0]<.025*.025){
         const Eigen::Vector3d delta=(*cloud_)[near.front()].getVector3fMap().cast<double>()-z.p;
         occluded=std::abs(z.n.dot(delta))>std::max(.025,2.5*z.rough);
       }
     }
     z.status=occluded?5:1;
     results.push_back(z);
   }
   return results;
 }
};
struct PairRow {std::size_t id;double gap,epsilon,margin;};
struct PairScore {
 int common=0,count=0,blocks=0,physical=0,positive=0;
 double ea=0,eb=0,physical_delta=0,without_best=0,max_share=0;
 std::vector<PairRow> selected;
 bool better() const {
   const double delta=eb-ea;
   return count>=30&&blocks>=6&&physical>=3&&std::abs(delta)>.10*std::max(ea,eb)
     &&delta*physical_delta>0&&delta*without_best>0;
 }
};
inline PairScore score(const std::vector<Ray>& scan,const std::vector<Prediction>& a,
 const std::vector<Prediction>& b,const Cloud& input,const Eigen::Vector3d& axis,int method,unsigned seed,
 const std::vector<unsigned char>* allowed=nullptr){
 PairScore out;
 std::map<Cell,std::vector<PairRow>> groups;
 for(std::size_t i=0;i<scan.size();++i){
   if(!a[i].valid()||!b[i].valid()||(allowed&&!(*allowed)[i]))continue;
   const double d=b[i].depth-a[i].depth;
   // This is an empirical risk margin, never a certified pose error bound.
   const double e=.015+2.*std::max(a[i].rough/a[i].incidence,b[i].rough/b[i].incidence);
   const double m=std::max(0.,d*d-2*e*std::abs(d));
   groups[t4::cell(input,scan[i].id,.30)].push_back({i,d,e,m});
   ++out.common;
 }
 std::mt19937 rng(seed);
 std::map<Cell,std::pair<double,int>> physical;
 for(auto& item:groups){
   auto& g=item.second;
   const auto quota=std::max<std::size_t>(1,g.size()/2);
   if(method==1){
     // Equal-budget spatial representatives with finer subcell coverage.
     std::stable_sort(g.begin(),g.end(),[&](auto x,auto y){return t4::cell(input,scan[x.id].id,.15)<t4::cell(input,scan[y.id].id,.15);});
     std::vector<PairRow> first,rest;
     for(auto r:g){
       if(first.empty()||t4::cell(input,scan[first.back().id].id,.15)!=t4::cell(input,scan[r.id].id,.15))first.push_back(r);
       else rest.push_back(r);
     }
     first.insert(first.end(),rest.begin(),rest.end());g=std::move(first);
   }
   if(method==2)std::shuffle(g.begin(),g.end(),rng);
   if(method>=3){
     auto key=[&](const PairRow& r){
       if(method==3)return std::pow(a[r.id].n.dot(axis),2);
       if(method==4)return std::abs(r.gap)*a[r.id].incidence;
       return r.margin;
     };
     std::stable_sort(g.begin(),g.end(),[&](auto x,auto y){return key(x)>key(y);});
   }
   if(method)g.resize(quota);
   double la=0,lb=0;
   for(const auto& r:g){
     const auto i=r.id;
     const double A=std::pow(a[i].error,2),B=std::pow(b[i].error,2);
     la+=A;lb+=B;
     const auto p=a[i].p;
     // A long wall is collapsed along its dominant tangent into a plane bin.
     const Eigen::Vector3d n=a[i].n;
     Eigen::Index k;n.cwiseAbs().maxCoeff(&k);
     const auto key=Cell{int(k),int(std::floor(p[k]/.25)), k==2?0:int(std::floor(p[2]/1.0))};
     auto& bin=physical[key];bin.first+=B-A;++bin.second;
     out.selected.push_back(r);out.positive+=r.margin>0;
   }
   out.ea+=la/g.size();out.eb+=lb/g.size();++out.blocks;
 }
 out.count=out.selected.size();out.physical=physical.size();
 if(out.blocks){out.ea/=out.blocks;out.eb/=out.blocks;}
 double peak=0,absolute=0;
 for(const auto& x:physical){
   const double v=x.second.first/x.second.second;
   out.physical_delta+=v;absolute+=std::abs(v);
   if(std::abs(v)>std::abs(peak))peak=v;
 }
 out.without_best=out.physical_delta-peak;
 if(absolute>0)out.max_share=std::abs(peak)/absolute;
 return out;
}
}
