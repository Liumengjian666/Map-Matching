#pragma once
#include "range_geometry.hpp"

namespace t5 {
using t4::Candidate;
using t4::Refine;
struct Bank {
 std::vector<Candidate> slots;
 double radius=0,sigma=0,t0=0;
 bool extended=false,outward=false;
};
inline Bank search(Native& solver,const V6& x,const L5& S,const V6& w,double h0,double sigma,int policy){
 Bank z;z.sigma=sigma;
 auto start=Time::now();
 if(policy==0){
   z.slots=t4::bank(solver,x,S,w,h0);
   z.radius=h0;z.t0=seconds(start);
   z.outward=z.slots.front().cost<z.slots[1].cost||z.slots.back().cost<z.slots[z.slots.size()-2].cost;
   return z;
 }
 const double radius=policy==1?2.2:(policy==2?std::clamp(.50+3*sigma,.50,2.2):h0);
 const int n=std::min(11,int(std::ceil(radius/.2-1e-10)));
 auto insert=[&](int k){
   const double u=k*.2;const V6 center=x+u*w;
   const auto fit=solver.profile(center,S);
   z.slots.push_back({u,fit.e.cost,fit.kkt,center+S*fit.delta});
 };
 for(int i=-n;i<=n;++i)insert(i);
 z.outward=(z.slots.front().cost<z.slots[1].cost||z.slots.back().cost<z.slots[z.slots.size()-2].cost);
 const auto base=z.slots[n].cost;
 const bool competitive=z.slots.front().cost<=.90*base||z.slots.back().cost<=.90*base;
 if(policy==3&&n<11&&(z.outward||competitive)){
   for(int i=n+1;i<=11;++i){insert(-i);insert(i);}
   std::sort(z.slots.begin(),z.slots.end(),[](const auto& a,const auto& b){return a.u<b.u;});
   z.extended=true;
 }
 z.radius=std::abs(z.slots.front().u);
 z.t0=seconds(start);
 return z;
}
inline std::vector<Candidate> peaks(Native& solver,const V6& x,const L5& S,const V6& w,const Bank& bank){
 const auto modes=t4::modes(bank.slots);
 std::vector<Candidate> result;
 for(auto i:modes){
   auto best=bank.slots[i];
   if(best.u!=0.)for(double u:{best.u-.10,best.u+.10}){
     if(std::abs(u)>bank.radius)continue;
     const V6 middle=x+u*w;
     const auto fit=solver.profile(middle,S);
     if(fit.e.cost<best.cost)best={u,fit.e.cost,fit.kkt,middle+S*fit.delta};
   }
   result.push_back(best);
 }
 return result;
}
struct Result {
 Pose final=Pose::Identity(), coarse=Pose::Identity();
 Eigen::Vector3d axis=Eigen::Vector3d::UnitX();
 Bank bank;
 std::vector<Candidate> modes;
 std::vector<std::tuple<unsigned,unsigned,PairScore>> pairs;
 Refine fit;
 std::string state="NORMAL",final_check="NOT_RUN";
 unsigned winner=0,geometry_hits=0,coarse_points=0;
 double ratio=1.,det_s=0.,coarse_s=0.,geom_s=0.,fine_s=0.,guard_s=0.,strong_m=0.,rotation_deg=0.,strong_cost=0.;
 bool trigger=false,admitted=false,switched=false;
};
inline Result decide(Native& solver,FineMap& fine,SurfaceIndex* surface,const Cloud::Ptr& raw,
 const Cloud::Ptr& all,const Pose& base,const Pose& pred,const Eigen::Matrix3d& cov,char arm,double speed,double dt,const std::vector<Eigen::Vector3f>* origins=nullptr){
 Result z;z.final=z.coarse=base;
 auto start=Time::now();
 auto small=voxel(raw,.20);
 const auto stats=geometry(*small,base,fine.pairs(*small,base));
 z.det_s=seconds(start);z.ratio=stats.ratio;z.axis=stats.axis;z.geometry_hits=stats.count;
 z.trigger=z.ratio<.05&&stats.count>=250;
 if(!z.trigger&&arm!='B')return z;
 const V6 x=chart(base);const auto w=weak(z.axis);const auto S=strong(z.axis);
 auto source=t4::fine_source(*raw);
 if(arm=='B'){
   auto p=x;
   for(int i=0;i<3;++i){
     const auto h=fine.pairs(*source,solver.transform(p));
     if(h.size()<30)break;
     p=patch(*source,solver,p,h,z.axis,true,false);
   }
   z.fine_s=seconds(start)-z.det_s;
   z.admitted=(p-x).norm()>1e-6;
   if(z.admitted)z.final=solver.transform(p);
   z.state=z.admitted?"ICP_CONTROL":"REFINEMENT_REJECTED";
   return z;
 }
 start=Time::now();
 const auto pool=t4::coarse_pool(all,solver,x,S,w,'S',45101);
 z.coarse_points=pool->size();
 solver.setInputSource(pool);
 const auto fit=solver.profile(x,S);
 V6 center=x+S*fit.delta;
 z.coarse_s=seconds(start);
 const bool rank=arm=='E'||arm=='F';
 const bool multi=rank||arm=='D';
 int method=arm=='F'?5:0;
 std::vector<Ray> beams;
 std::vector<std::vector<Prediction>> geometry_cache;
 if(multi){
   const double innovation=std::abs(z.axis.dot((base.block<3,1>(0,3)-pred.block<3,1>(0,3)).cast<double>()));
   const double radius=std::clamp(.50+3.*innovation+4.*speed*dt,.50,2.);
   const double sigma=std::sqrt(std::max(0.,(z.axis.transpose()*cov*z.axis).value()));
   z.bank=search(solver,x,S,w,radius,sigma,3);
   auto t=Time::now();
   z.modes=peaks(solver,x,S,w,z.bank);
   z.bank.t0+=seconds(t);
   if(arm=='D'){
     const auto best=std::min_element(z.modes.begin(),z.modes.end(),[](const auto& l,const auto& r){return l.cost<r.cost;});
     z.winner=std::distance(z.modes.begin(),best);
   }
   if(rank&&z.modes.size()>1){
     start=Time::now();
     beams=rays(*raw,.12,origins);
     auto& data=geometry_cache;
     for(const auto& k:z.modes)data.push_back(surface->predict(beams,solver.transform(k.x)));
     std::vector<unsigned> wins(z.modes.size());
     for(unsigned l=0;l<data.size();++l)for(unsigned r=l+1;r<data.size();++r){
       auto s=score(beams,data[l],data[r],*raw,z.axis,method,45101);
       const double delta=s.eb-s.ea;
       if(s.better())++wins[delta>0?l:r];
       z.pairs.push_back({l,r,std::move(s)});
     }
     for(unsigned i=0;i<wins.size();++i)if(wins[i]==wins.size()-1)z.winner=i;
     z.geom_s=seconds(start);
   }
   center=z.modes[z.winner].x;
 }
 z.switched=z.winner>0;
 z.state=z.switched&&rank?"MODE_EVIDENCE_SUFFICIENT":"MODE_UNRESOLVED";
 z.coarse=solver.transform(center);
 start=Time::now();z.fit=t4::refine(fine,solver,*source,center,z.axis,2);z.fine_s=seconds(start);
 V6 proposal=z.fit.out;
 if(z.fit.pass)z.state="REFINEMENT_IMPROVED";
 else if(z.switched&&rank&&z.fit.hits>=30&&z.fit.retention>=.65&&
         std::abs(t4::exact(z.fit.selected,-.12,.12))<.001){
   z.state="ALREADY_CONVERGED";proposal=center;
 }else{
   z.state=z.switched?"REFINEMENT_REJECTED":"MODE_UNRESOLVED";
   return z;
 }
 if(z.switched&&rank){
   start=Time::now();
   const auto current=surface->predict(beams,solver.transform(proposal));
   for(unsigned i=0;i<z.modes.size();++i)if(i!=z.winner){
     const auto& other=geometry_cache[i];
     const auto c=score(beams,current,other,*raw,z.axis,method,45101);
     if(!c.better()||c.eb<=c.ea){
       z.final_check="FINAL_GEOMETRY_REJECTED";z.geom_s+=seconds(start);return z;
     }
   }
   z.geom_s+=seconds(start);
 }
 start=Time::now();
 solver.setInputSource(all);
 const V6 same=x+w*w.dot(proposal-x);
 const auto strong_fit=solver.profile(same,S);
 const V6 gap=proposal-same-S*strong_fit.delta;
 z.strong_m=gap.head<3>().norm();
 z.rotation_deg=gap.tail<3>().norm()*180./std::acos(-1.);
 z.strong_cost=solver.evaluate(proposal,false).cost-strong_fit.e.cost;
 z.guard_s=seconds(start);
 z.admitted=z.strong_m<=.020&&z.rotation_deg<=.2&&z.strong_cost<=.002;
 z.final_check=z.admitted?"FINAL_PASS":"FINAL_STRONG_REJECTED";
 if(z.admitted)z.final=solver.transform(proposal);
 return z;
}
}
