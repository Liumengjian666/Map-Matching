#pragma once
#include "fine_online.hpp"
#include <limits>
#include <tuple>

namespace t4 {
using namespace t3;
using Hits=std::vector<Hit>;
using Cell=std::array<int,3>;
inline Cell cell(const Cloud& p,int i,double size){
 const auto x=p[i].getVector3fMap()/size;
 return {int(std::floor(x.x())),int(std::floor(x.y())),int(std::floor(x.z()))};
}
// Restrict the measured ROI before indexing. The original scan can contain
// far returns that overflow any full-cloud 3.5 cm PCL voxel grid.
inline Cloud::Ptr fine_source(const Cloud& raw,std::vector<int>* ids=nullptr){
 Cloud::Ptr out(new Cloud);
 std::map<Cell,int> retained;
 for(int i=0;i<int(raw.size());++i){
   const auto point=raw[i].getVector3fMap();
   const double range2=point.squaredNorm();
   if(!std::isfinite(range2)||range2<.42*.42||range2>8.*8.)continue;
   if(retained.emplace(cell(raw,i,.035),i).second) {
     out->push_back(raw[i]);
     if(ids)ids->push_back(i);
   }
 }
 return out;
}
inline std::vector<const Hit*> lookup(const Hits& hits,std::size_t size){
 std::vector<const Hit*> by_id(size,nullptr);
 for(const auto& h:hits) by_id[h.id]=&h;
 return by_id;
}
inline double loss(double r){return std::min(.01,r*r);}
struct Sample {int id;double r,a,w;};
inline double objective(const std::vector<Sample>& data,double x){
 double value=0;
 for(const auto& s:data)value+=s.w*loss(s.r+s.a*x);
 return value;
}
// Each event adds or removes one quadratic from the clipped objective.
inline double exact(const std::vector<Sample>& data,double lo,double hi){
 struct Event {double x,h,g,c;};
 std::vector<Event> edges;
 double H=0,G=0,C=0;
 for(const auto& s:data){
   C+=s.w*.01;
   if(std::abs(s.a)<1e-12){C+=s.w*(loss(s.r)-.01);continue;}
   double l=(-.1-s.r)/s.a,r=(.1-s.r)/s.a;
   if(l>r)std::swap(l,r);
   const double h=s.w*s.a*s.a,g=s.w*s.a*s.r,c=s.w*(s.r*s.r-.01);
   if(l<=lo&&r>lo){H+=h;G+=g;C+=c;}
   if(l>lo&&l<hi)edges.push_back({l,h,g,c});
   if(r>lo&&r<hi)edges.push_back({r,-h,-g,-c});
 }
 std::sort(edges.begin(),edges.end(),[](const auto& a,const auto& b){return a.x<b.x;});
 double best=std::clamp(0.,lo,hi),value=objective(data,best),left=lo;
 auto consider=[&](double right){
   const double x=H>1e-10?std::clamp(-G/H,left,right):left;
   const double e=(H*x+2*G)*x+C;
   if(e<value-1e-12){best=x;value=e;}
 };
 for(const auto& e:edges){consider(e.x);H+=e.h;G+=e.g;C+=e.c;left=e.x;}
 consider(hi);
 return best;
}
inline Cloud::Ptr coarse_pool(const Cloud::Ptr& full,Native& solver,const V6& x,const L5& S,const V6& w,char scheme,unsigned seed){
 if(scheme=='R')return solver.select(*full,x,S,w,.25,true);
 if(scheme=='U')return full;
 std::map<Cell,std::vector<int>> groups;
 for(int i=0;i<int(full->size());++i)groups[cell(*full,i,2.)].push_back(i);
 Cloud::Ptr pool(new Cloud);
 std::mt19937 rng(seed);
 for(auto& entry:groups){
   auto& ids=entry.second;
   const int count=std::max(1,int(std::round(.25*ids.size())));
   if(scheme=='V'){
     std::map<Cell,std::vector<int>> voxels;
     for(int i:ids)voxels[cell(*full,i,.20)].push_back(i);
     ids.clear();
     // Round-robin preserves the exact 2 m cell quota, including saturated coarse voxels.
     for(std::size_t layer=0;int(ids.size())<count;++layer)
       for(const auto& v:voxels)if(v.second.size()>layer)ids.push_back(v.second[layer]);
   }else std::shuffle(ids.begin(),ids.end(),rng);
   for(int k=0;k<count;++k)pool->push_back((*full)[ids[k]]);
 }
 return pool;
}
inline double signed_projection(const Hit& a,const Hit& b){
 return std::abs(a.n.dot(a.q-b.q));
}
// Probe stability at real neighboring correspondence sites. Missing support is unknown.
inline std::vector<double> reliability(const Cloud& source,const Pose& at,const Eigen::Vector3d& axis,
                                       const Hits& center,const Hits& left,const Hits& right){
 auto l=lookup(left,source.size()),r=lookup(right,source.size());
 std::vector<double> rel(source.size());
 for(const auto& q:center){
   if(!l[q.id]||!r[q.id])continue;
   const double normal=std::min(std::abs(q.n.dot(l[q.id]->n)),std::abs(q.n.dot(r[q.id]->n)));
   const double offset=std::max(signed_projection(q,*l[q.id]),signed_projection(q,*r[q.id]));
   const Eigen::Vector3d ray=(at.block<3,3>(0,0)*source[q.id].getVector3fMap()).cast<double>().normalized();
   const double inc=std::abs(q.n.dot(ray));
   const double projection=std::abs(q.n.dot(axis));
   if(normal<.90||offset>.035)continue;
   rel[q.id]=normal*std::min(1.,inc/.5)/(1+std::pow(offset/.015,2)+.25*projection*projection);
 }
 return rel;
}
inline std::vector<Sample> samples(const Cloud& source,const Hits& mid,const Eigen::Vector3d& axis,
 const std::vector<double>& rel,const std::vector<double>& diff,int method,unsigned seed){
 std::map<Cell,std::vector<const Hit*>> groups;
 for(const auto& h:mid)groups[cell(source,h.id,.24)].push_back(&h);
 std::vector<Sample> out;
 std::mt19937 rng(seed);
 for(auto& item:groups){
   auto& ids=item.second;
   const auto quota=std::max<std::size_t>(1,ids.size()/2);
   auto score=[&](const Hit& h){
     const double a=h.n.dot(axis);const double curvature=a*a*(std::abs(h.r)<.1);
     if(method==3)return curvature;
     if(method==4)return diff[h.id];
     if(method==5)return curvature*diff[h.id];
     if(method==6)return curvature*rel[h.id];
     return curvature*rel[h.id]*diff[h.id];
   };
   if(method==1){
     std::stable_sort(ids.begin(),ids.end(),[&](auto a,auto b){return cell(source,a->id,.08)<cell(source,b->id,.08);});
     std::vector<const Hit*> first,rest;
     for(auto h:ids){
       if(first.empty()||cell(source,first.back()->id,.08)!=cell(source,h->id,.08))first.push_back(h);
       else rest.push_back(h);
     }
     first.insert(first.end(),rest.begin(),rest.end());ids=std::move(first);
   }
   if(method==2)std::shuffle(ids.begin(),ids.end(),rng);
   if(method>=3)std::stable_sort(ids.begin(),ids.end(),[&](auto a,auto b){return score(*a)>score(*b);});
   if(method)ids.resize(quota);
   for(const auto* h:ids)out.push_back({h->id,h->r,h->n.dot(axis),1./ids.size()});
 }
 return out;
}

struct Refine {
 V6 out;
 double before=0,after=0,retention=0,H=0,g=0,second_H=0,second_g=0;
 unsigned hits=0,active_before=0,active_after=0,changed=0,queries=0;
 bool pass=false;
 Hits original;
 std::vector<Sample> selected;
};
inline Refine refine(FineMap& map,Native& solver,const Cloud& cloud,const V6& x,
 const Eigen::Vector3d& axis,int level,int method=0,unsigned seed=45101){
 const auto w=weak(axis);
 Refine z;z.out=x;
 z.original=map.pairs(cloud,solver.transform(x));++z.queries;
 if(z.original.size()<30)return z;
 std::vector<double> rel(cloud.size(),1),diff(cloud.size(),0);
 if(level>=3||method>=4){
   const auto l=map.pairs(cloud,solver.transform(x-.035*w)),r=map.pairs(cloud,solver.transform(x+.035*w));z.queries+=2;
   rel=reliability(cloud,solver.transform(x),axis,z.original,l,r);
   const auto L=lookup(l,cloud.size()),R=lookup(r,cloud.size());
   for(const auto& h:z.original)
     if(L[h.id]&&R[h.id]&&(L[h.id]->detail||R[h.id]->detail))
       diff[h.id]=signed_projection(*L[h.id],*R[h.id]);
 }
 z.selected=samples(cloud,z.original,axis,rel,diff,method,seed);
 // L3 uses continuous block reliability, L4 also ranks the observations.
 if(level>=3)for(auto& s:z.selected)s.w*=.10+.90*rel[s.id];
 z.hits=z.selected.size();
 if(z.hits<30)return z;
 double u=0;
 for(const auto& s:z.selected)if(std::abs(s.r)<.1){z.H+=s.w*s.a*s.a;z.g+=s.w*s.a*s.r;++z.active_before;}
 if(z.H<1e-8)return z;
 if(level==0)u=w.dot(patch(cloud,solver,x,z.original,axis,false,false)-x);
 else u=exact(z.selected,-.12,.12);
 if(level>=2){
   const auto updated=map.pairs(cloud,solver.transform(x+u*w));++z.queries;
   const auto mid=lookup(updated,cloud.size());
   std::vector<Sample> rows;
   for(const auto& s:z.selected)if(const auto* h=mid[s.id]){
     Sample v{s.id,h->r,h->n.dot(axis),s.w};
     if(std::abs(v.r)<.1){z.second_H+=v.w*v.a*v.a;z.second_g+=v.w*v.a*v.r;}
     rows.push_back(v);
   }
   if(rows.size()>=.65*z.hits)u+=exact(rows,-.12-u,.12-u);
 }
 const auto retraced=map.pairs(cloud,solver.transform(x+u*w));++z.queries;
 const auto before=lookup(z.original,cloud.size()), after=lookup(retraced,cloud.size());
 unsigned count=0;double mass=0;
 for(const auto& s:z.selected)if(const auto* h=after[s.id]){
   z.before+=s.w*loss(s.r);z.after+=s.w*loss(h->r);
   mass+=s.w;++count;z.active_after+=std::abs(h->r)<.1;
   z.changed+=(h->q-before[s.id]->q).norm()>.035;
 }
 z.retention=double(count)/z.hits;
 if(mass>0){z.before/=mass;z.after/=mass;}
 z.pass=z.retention>=.65&&count>=30&&z.after+1e-8<z.before&&std::abs(u)>1e-5;
 if(z.pass)z.out=x+u*w;
 return z;
}

struct Candidate {double u,cost,kkt;V6 x;};
struct Comparison {unsigned common=0,detail=0,blocks=0,diff_blocks=0,compared=0;double all=0,fine=0,reliable=0,median_diff=0,reliable_base=0;};
inline Comparison compare(FineMap& map,Native& solver,const Cloud& scan,const V6& a,const V6& b){
 const auto first=map.pairs(scan,solver.transform(a)),second=map.pairs(scan,solver.transform(b));
 const auto table=lookup(second,scan.size());
 std::map<Cell,std::vector<std::array<double,5>>> grouped;
 Comparison result;
 const Eigen::Matrix4d transform=(solver.transform(a)*solver.transform(b).inverse()).cast<double>();
 std::vector<double> offsets;
 for(const auto& h:first)if(const auto* j=table[h.id]){
   const Eigen::Vector3d projected=transform.block<3,3>(0,0)*j->q+transform.block<3,1>(0,3);
   const double d=std::abs(h.n.dot(h.q-projected));
   const double normal=std::abs(h.n.dot(transform.block<3,3>(0,0)*j->n));
   const bool detail=h.detail||j->detail;
   const double diff=loss(h.r)-loss(j->r);
   ++result.common;result.detail+=detail;
   if(detail)offsets.push_back(d);
   grouped[cell(scan,h.id,.32)].push_back({diff,detail?diff:0.,detail&&normal>=.9&&d>=.025?diff:0.,detail&&normal>=.9&&d>=.025?1.:0.,loss(h.r)});
 }
 for(const auto& group:grouped){
   double a0=0,a1=0,a2=0,base=0;unsigned n=0;
   for(const auto& x:group.second){a0+=x[0];a1+=x[1];a2+=x[2];n+=int(x[3]);base+=x[3]*x[4];}
   result.all+=a0/group.second.size(); result.fine+=a1/group.second.size();
   if(n){result.reliable+=a2/n;result.reliable_base+=base/n;++result.diff_blocks;result.compared+=n;}
 }
 result.blocks=grouped.size();
 if(result.blocks){result.all/=result.blocks;result.fine/=result.blocks;}
 if(result.diff_blocks){result.reliable/=result.diff_blocks;result.reliable_base/=result.diff_blocks;}
 if(!offsets.empty()){std::nth_element(offsets.begin(),offsets.begin()+offsets.size()/2,offsets.end());result.median_diff=offsets[offsets.size()/2];}
 return result;
}
inline std::vector<Candidate> bank(Native& solver,const V6& base,const L5& S,const V6& w,double radius,double spacing=.20){
 const unsigned half=std::max(2,int(std::ceil(radius/spacing)));
 std::vector<Candidate> grid;
 for(int i=-int(half);i<=int(half);++i){
   const double u=radius*i/half;
   const V6 x=base+u*w;
   auto result=solver.profile(x,S);
   grid.push_back({u,result.e.cost,result.kkt,x+S*result.delta});
 }
 return grid;
}
inline std::vector<std::size_t> modes(const std::vector<Candidate>& grid){
 const auto center=grid.size()/2;
 std::vector<std::size_t> result{center},peaks;
 for(std::size_t i=1;i+1<grid.size();++i)if(std::abs(grid[i].u)>=.50&&
     grid[i].cost<grid[i-1].cost&&grid[i].cost<grid[i+1].cost&&grid[i].cost<=.90*grid[center].cost)
   peaks.push_back(i);
 std::stable_sort(peaks.begin(),peaks.end(),[&](auto a,auto b){return grid[a].cost<grid[b].cost;});
 for(const auto i:peaks)if(std::none_of(result.begin(),result.end(),[&](auto j){return std::abs(grid[i].u-grid[j].u)<.50-1e-8;}))
   result.push_back(i);
 return result;
}
}

namespace t4 {
struct Decision {
 Pose final,coarse;Eigen::Vector3d axis;
 std::vector<Candidate> grid;std::vector<std::pair<std::size_t,Comparison>> comparisons;
 Refine fine;
 Cloud::ConstPtr coarse_source;
 double ratio=1,detect_s=0,selection_s=0,profile_s=0,bank_s=0,compare_s=0,fine_s=0,guard_s=0;
 double guard_m=0,guard_deg=0,guard_cost=0;
 unsigned hits=0,retained=0;
 bool trigger=false,admitted=false,guard=false,switched=false;
 std::size_t winner=0;
};
inline Decision decide(Native& solver,FineMap& map,const Cloud::Ptr& raw,const Cloud::Ptr& full,
                        const Pose& base,const Pose& pred,char arm,double causal_speed,double interval){
 Decision z;z.final=z.coarse=base;
 auto start=Time::now();
 auto small=voxel(raw,.20f);
 const auto g=geometry(*small,base,map.pairs(*small,base));
 z.detect_s=seconds(start);z.hits=g.count;z.ratio=g.ratio;z.axis=g.axis;
 z.trigger=g.count>=250&&g.ratio<.05;
 if(!z.trigger&&arm!='G')return z;
 const auto S=strong(g.axis);const auto w=weak(g.axis);
 const auto x=chart(base);
 auto x0=x;
 auto source=fine_source(*raw);
 if(arm=='G'){
   const auto begin=Time::now();
   for(int k=0;k<3;++k){
     const auto h=map.pairs(*source,solver.transform(x0));
     if(h.size()<30)break;
     const auto next=patch(*source,solver,x0,h,g.axis,true,false);
     if((next-x0).norm()<1e-6)break;
     x0=next;
   }
   z.final=solver.transform(x0);z.admitted=(x0-x).norm()>1e-6;z.fine_s=seconds(begin);return z;
 }
 start=Time::now();
 auto selected=coarse_pool(full,solver,x,S,w,(arm=='B'||arm=='D')?'S':'R',45101);
 z.selection_s=seconds(start);z.retained=selected->size();z.coarse_source=selected;
 solver.setInputSource(selected);
 start=Time::now();
 const auto coarse=solver.profile(x,S);
 x0=x+S*coarse.delta;
 z.profile_s=seconds(start);
 if(arm=='F'){
   const double innovation=std::abs(g.axis.dot((base.block<3,1>(0,3)-pred.block<3,1>(0,3)).cast<double>()));
   const double radius=std::clamp(.50+3.*innovation+4.*causal_speed*interval,.50,2.);
   start=Time::now();z.grid=bank(solver,x,S,w,radius);z.bank_s=seconds(start);
   z.winner=z.grid.size()/2;
   const auto candidates=modes(z.grid);
   start=Time::now();
   std::vector<std::size_t> qualifying;
   for(const auto i:candidates)if(i!=z.grid.size()/2){
     const auto c=compare(map,solver,*source,x0,z.grid[i].x);
     z.comparisons.push_back({i,c});
     if(c.common>=30&&c.diff_blocks>=6&&c.reliable>.10*c.reliable_base&&c.fine>0)qualifying.push_back(i);
   }
   // Multiple independently plausible alternatives remain undecided without pairwise dominance.
   if(qualifying.size()==1){z.winner=qualifying.front();x0=z.grid[z.winner].x;z.switched=true;}
   z.compare_s=seconds(start);
 }
 z.coarse=solver.transform(x0);
 start=Time::now();
 z.fine=refine(map,solver,*source,x0,g.axis,arm=='D'||arm=='E'||arm=='F'?4:2,
               arm=='D'||arm=='E'||arm=='F'?6:0);
 z.fine_s=seconds(start);
 if(!z.fine.pass)return z;
 start=Time::now();
 solver.setInputSource(full);
 const V6 same_u=x+w*w.dot(z.fine.out-x);
 const auto condition=solver.profile(same_u,S);
 const V6 delta=z.fine.out-(same_u+S*condition.delta);
 z.guard_m=delta.head<3>().norm();
 z.guard_deg=delta.tail<3>().norm()*180./std::acos(-1.);
 z.guard_cost=solver.evaluate(z.fine.out,false).cost-condition.e.cost;
 z.guard=z.guard_m<=.020&&z.guard_deg<=.2&&z.guard_cost<=.002;
 z.guard_s=seconds(start);
 z.admitted=z.guard;
 if(z.admitted)z.final=solver.transform(z.fine.out);
 return z;
}
}
