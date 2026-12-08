#include "surface.hpp"

namespace surface {
namespace {
constexpr double compatible_cosine=0.9986295347545738; // cos(3 deg)

M withoutNormal(const Leaf& leaf) {
  const M vectors=leaf.getEvecs();
  const V vals=leaf.getEvals();
  return vectors.col(1)*vectors.col(1).transpose()/vals(1)
       + vectors.col(2)*vectors.col(2).transpose()/vals(2);
}

double nativeDistance(const Leaf& leaf,const Eigen::Vector3f& x) {
  const Eigen::Vector3f e=(x.cast<double>()-leaf.getMean()).cast<float>();
  return e.dot(leaf.getInverseCov().cast<float>()*e);
}
}

Eval Objective::evaluate(const bievr::Pointcloud& points,const T& pose,bool conditioned,
                         std::vector<PointTerms>* terms,bool derivatives) const {
  if(terms) terms->resize(points.size());
  return tbb::parallel_deterministic_reduce(tbb::blocked_range<size_t>(0,points.size(),128),Eval{},
    [&](const auto& range,Eval out) {
      std::vector<const Leaf*> leaves;
      leaves.reserve(7);
      for(size_t i=range.begin();i!=range.end();++i) {
        PointTerms point;
        const V p=points[i],x=pose*p;
        pcl::PointXYZI query;
        query.getVector3fMap()=x.cast<float>();
        coarse_.getNeighborhoodAtPoint7(query,leaves);
        if(terms) {
          point.used=leaves.size();
          std::copy(leaves.begin(),leaves.end(),point.neighbors.begin());
        }
        ++out.coarse_queries;
        out.leaf_pairs+=leaves.size();
        if(!leaves.empty()) ++out.direct;
        Fine h;
        bool fine_valid=false;
        const bievr::Voxel* patch=nullptr;
        if(conditioned) {
          size_t key=fine_.hashIndex(x);
          ++out.fine_queries;
          patch=fine_.getVoxel(key);
          if(!patch && fine_.nearestVoxel(x,key)) patch=fine_.getVoxel(key);
          out.chart+=patch!=nullptr;
          double author_height;
          if(patch) {
            const V local=patch->T_C_W_*x;
            out.valid+=bievr::getSubPixelValue(patch,local.x()*fine_.inv_px_size,
                                                   local.y()*fine_.inv_px_size,author_height);
            fine_valid=height(*patch,fine_.inv_px_size,x,h)&&std::abs(h.residual)<=.1;
          }
        }
        double best=std::numeric_limits<double>::infinity();
        if(fine_valid) {
          const V surface=x-h.normal*h.residual;
          for(const auto* leaf:leaves) {
            const V eigenvalues=leaf->getEvals(),n=leaf->getEvecs().col(0);
            if(eigenvalues(0)<=0 || eigenvalues(1)<2*eigenvalues(0) ||
                std::abs(n.dot(h.normal))<compatible_cosine ||
                std::abs(n.dot(surface-leaf->getMean()))>2*std::sqrt(eigenvalues(0))) continue;
            const double d=nativeDistance(*leaf,query.getVector3fMap());
            if(d<best) {best=d;point.leaf=leaf;point.patch=patch;}
          }
        }
        V gradient=V::Zero();
        M curvature=M::Zero();
        for(const auto* leaf:leaves) {
          const V e=x-leaf->getMean();
          const double raw=kernel_.reward(nativeDistance(*leaf,query.getVector3fMap()));
          point.native+=raw;
          M Q=leaf->getInverseCov();
          V b=Q*e;
          double reward=raw;
          if(leaf==point.leaf) {
            Q=withoutNormal(*leaf);
            const double lambda=leaf->getEvals()(0);
            reward=kernel_.reward(e.dot(Q*e)+h.residual*h.residual/lambda);
            point.delta=reward-raw;
            point.selected_raw=raw;
            b=Q*e+h.residual/lambda*h.gradient;
            Q.noalias()+=h.gradient*h.gradient.transpose()/lambda;
          }
          if(derivatives) {
            const double weight=kernel_.decay*reward;
            gradient.noalias()+=weight*b;
            curvature.noalias()+=weight*Q;
          }
        }
        out.native+=point.native;
        out.reward+=point.native+point.delta;
        out.replaced+=point.leaf!=nullptr;
        if(terms) (*terms)[i]=point;
        if(derivatives) {
          J36 jac;
          jac<<pose.linear(),-pose.linear()*bievr::skew(p)/5.;
          out.grad.noalias()+=jac.transpose()*gradient;
          out.psd.noalias()+=jac.transpose()*curvature*jac;
        }
      }
      return out;
    },[](Eval a,const Eval& b){a.merge(b);return a;});
}

double Objective::fixedTrial(const bievr::Pointcloud& points,const T& pose,
                             const std::vector<PointTerms>& base) const {
  double total=0.;
  for(size_t i=0;i<points.size();++i) {
    const V x=pose*points[i];
    const auto& b=base[i];
    Fine h;
    if(b.patch && !height(*b.patch,fine_.inv_px_size,x,h))
      return std::numeric_limits<double>::quiet_NaN();
    for(size_t j=0;j<b.used;++j) {
      const auto& leaf=*b.neighbors[j];
      if(&leaf==b.leaf) {
        const V e=x-leaf.getMean();
        total+=kernel_.reward(e.dot(withoutNormal(leaf)*e)+h.residual*h.residual/leaf.getEvals()(0));
      } else total+=kernel_.reward(nativeDistance(leaf,x.cast<float>()));
    }
  }
  return total;
}

Result Objective::optimize(const bievr::Pointcloud& points,const T& seed,std::ostream* trace) const {
  Result r;
  r.pose=seed;
  std::vector<PointTerms> from,to;
  auto eval=[&](const T& pose,std::vector<PointTerms>& selected,bool derivatives) {
    Eval value=evaluate(points,pose,true,&selected,derivatives);
    r.total_coarse_queries+=value.coarse_queries;
    r.total_fine_queries+=value.fine_queries;
    return value;
  };
  r.initial=r.final=eval(seed,from,true);
  if(!r.initial.replaced) return r;
  for(size_t iter=0;iter<20;++iter) {
    M66 H=r.final.psd;
    H.diagonal().array()+=std::max(1.,H.diagonal().maxCoeff())*1e-6;
    const V6 solved=H.ldlt().solve(-r.final.grad);
    if(!solved.allFinite() || solved.norm()<1e-5) break;
    V6 d=solved*std::min(1.,.1/solved.norm());
    bool accepted=false;
    for(int attempt=0;attempt<8;++attempt,d*=.5) {
      const T target=step(r.pose,d);
      const Eval trial=eval(target,to,false);
      ++r.trials;
      double guarded=trial.native-r.final.native;
      size_t common=0;
      for(size_t i=0;i<points.size();++i) {
        if(from[i].leaf && from[i].leaf==to[i].leaf && from[i].patch==to[i].patch) {
          guarded+=to[i].delta-from[i].delta;
          ++common;
        }
      }
      const double actual=trial.reward-r.final.reward;
      accepted=actual>0 && guarded>0;
      r.rejected_support+=actual>0 && !accepted;
      if(trace) {
        const double fixed=fixedTrial(points,target,from);
        *trace<<iter<<','<<attempt<<','<<actual<<','<<guarded<<','<<fixed-r.final.reward<<','
              <<r.final.replaced<<','<<trial.replaced<<','<<common<<','<<accepted<<'\n';
      }
      if(!accepted) continue;
      r.pose=target;
      r.final=eval(r.pose,from,true);
      ++r.iterations;
      break;
    }
    if(!accepted || d.norm()<1e-5) break;
  }
  return r;
}
}
