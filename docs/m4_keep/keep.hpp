#pragma once
#include "direction.hpp"
#include <functional>
namespace bievr {
using W=Eigen::Vector3d;
struct Plane {
  W n,mu;
  double limit;
  const std::vector<Eigen::Vector3f>* reps=nullptr;
  bool covers(const W& w)const{
    if(!reps||!w.allFinite()||std::abs(n.dot(w-mu))>limit)return false;
    if((w.cast<float>().cast<double>().array().floor()-mu.array().floor()).abs().sum()>1)return false;
    for(auto& p:*reps)if((w-p.cast<double>()).squaredNorm()<=.30*.30)return true;
    return false;
  }
};
struct Candidate {
  bool fine=false,active=false;
  W w,g,normal;
  double residual;
  Plane h;
};
inline uint64_t order7(uint64_t i){
  uint64_t z=(i^7)+0x9e3779b97f4a7c15ULL;
  z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;
  z=(z^(z>>27))*0x94d049bb133111ebULL;
  return z^(z>>31);
}
struct Keep {
  char mode;
  std::vector<Candidate> rows;
  std::function<Plane(const W&)> query;
  std::vector<size_t> chosen;
  bool ready=false;
  size_t eligible=0,diff=0,bad=0,dense_hits=0;
  m2native::Direction axis;
  void choose(const IterationTrace& t,size_t dense){
    ready=true;
    dense_hits=t.count;
    axis=m2native::qualify(t,dense);
    if(!axis.single())return;
    const W d=axis.s.axes.col(0);
    std::vector<size_t> pool;
    for(size_t i=dense;i<rows.size();++i){
      auto& c=rows[i];
      if(!c.fine)continue;
      c.h=query(c.w);
      if(!c.h.covers(c.w)||std::abs(c.h.n.dot(c.normal))<m2native::cos20||
          !c.h.covers(c.w-c.residual*c.normal))continue;
      pool.push_back(i);
      c.active=std::abs(c.g.dot(d))<=std::abs(c.h.n.dot(d));
      if(c.active)chosen.push_back(i);
    }
    eligible=pool.size();
    std::sort(pool.begin(),pool.end(),[](size_t a,size_t b){return order7(a)<order7(b);});
    for(size_t k=0;k<pool.size();++k){
      bool shuffled=k<chosen.size();
      auto& c=rows[pool[k]];
      diff+=c.active!=shuffled;
      if(mode=='B')c.active=shuffled;
    }
    if(mode=='B'){pool.resize(chosen.size());chosen.swap(pool);}
  }
  bool valid(const Transform& T,const Pointcloud& p){
    for(size_t i:chosen)if(!rows[i].h.covers(T*p[i])){++bad;return false;}
    return true;
  }
};
}
