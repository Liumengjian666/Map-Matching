#pragma once
#include "r4.hpp"
#include "bievr_lio/utils.h"
#include <tbb/parallel_for.h>
namespace splitreg {
using namespace bievr;
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix3d;
struct Row {
  double real=0,model=0;
  Row6 j=Row6::Zero();
  bool valid=false;
};
struct Batch {
  std::vector<Row> rows;
  Accumulator sum,dense;
  IterationTrace info;
  bool supported()const{return dense.count>=250 && sum.count-dense.count>=250;}
};
inline double loss(double r){return std::abs(r)<=.1?.5*r*r:.1*(std::abs(r)-.05);}
inline Row6 planeJ(const Mat& R,const Mat& P,const Vec& n,const Vec& p){
  Row6 j;
  j.head<3>()=p.cross(R.transpose()*n).transpose();
  j.tail<3>()=n.transpose()*P*R;
  return j;
}
struct Result {
  Transform pose;
  int fine=0,coarse=0,tries=0,accepted=0,rejected=0;
  bool submit=false;
};
struct Joint {
  const BIEVRMap& map;
  const exclusive::Support& index;
  const Pointcloud& cloud;
  size_t cut;
  Transform seed;
  Mat P;
  Batch evaluate(const Transform& t,bool derivative)const{
    Batch b;
    b.rows.resize(cloud.size());
    b.sum.huber_delta=b.dense.huber_delta=.1;
    b.info.pose=t;
    const Vec offset=(P-Mat::Identity())*(t.translation()-seed.translation());
    std::vector<SupportCounts> counts(cut);
    tbb::parallel_for(tbb::blocked_range<size_t>(0,cloud.size(),128),[&](auto range){
      std::vector<exclusive::Grid::LeafConstPtr> leaves;
      for(size_t i=range.begin();i<range.end();++i){
        Row& a=b.rows[i];
        Vec p=cloud[i],w=t*p;
        if(i<cut){
          auto& c=counts[i];
          size_t k=map.hashIndex(w);
          const auto* v=map.getVoxel(k);
          if(!v){
            if(!map.nearestVoxel(w,k)||!(v=map.getVoxel(k))){++c.no_chart;continue;}
            ++c.nearest;
          }
          const Vec z=v->T_C_W_*w;
          double h,u,vv;
          double s=map.inv_px_size;
          if(!observedSample(v,z.x()*s,z.y()*s,h,u,vv,c))continue;
          a.real=a.model=z.z()-h;
          if(derivative){
            const Vec n=v->T_C_W_.linear().transpose()*Vec(-u*s,-vv*s,1);
            a.j=planeJ(t.linear(),Mat::Identity(),n,p);
          }
        }else{
          leaves.clear();
          const auto hit=index.query(w,leaves);
          if(!hit.surf)continue;
          const auto& h=*hit.surf;
          a.real=h.normal.dot(w-h.mean);
          a.model=a.real+h.normal.dot(offset);
          if(derivative)a.j=planeJ(t.linear(),P,h.normal,p);
        }
        a.valid=true;
      }
    });
    for(size_t i=0;i<b.rows.size();++i){
      if(i<cut)b.info.support.merge(counts[i]);
      const auto& a=b.rows[i];
      if(!a.valid)continue;
      if(!std::isfinite(a.real+a.model)||!a.j.allFinite())throw std::runtime_error("nonfinite row");
      b.sum.add(a.model,derivative?&a.j:nullptr);
      if(i<cut){
        b.dense.add(a.real,derivative?&a.j:nullptr);
        if(derivative&&i%2==0){
          ++b.info.a_count;
          const double w=std::abs(a.real)<=.1?1.:.1/std::abs(a.real);
          b.info.group_a.noalias()+=(w*a.j.transpose())*a.j;
        }
      }
    }
    b.info.H=b.dense.H;b.info.b=b.dense.b;b.info.count=b.dense.count;
    return b;
  }
  bool guard(const Batch& a,const Batch& b)const{
    if(!a.supported()||!b.supported())return false;
    for(int layer=0;layer<2;++layer){
      int base=0,both=0;double delta=0,model=0;
      for(size_t i=layer?cut:0;i<(layer?cloud.size():cut);++i){
        const auto& x=a.rows[i];const auto& y=b.rows[i];
        if(!x.valid)continue;
        ++base;if(!y.valid)continue;
        ++both;delta+=loss(y.real)-loss(x.real);model+=loss(y.model)-loss(x.model);
      }
      if(20*both<19*base||delta>0||model>0)return false;
    }
    return true;
  }
  Result solve(MatchTrace& trace)const{
    trace.reset();trace.map=&map;
    Result z;z.pose=seed;
    RegistrationConfig cfg;
    double lambda=-1;
    for(int it=0;it<cfg.max_iterations;++it){
      auto a=evaluate(z.pose,true);
      auto& e=trace.iterations[trace.size++];e=a.info;
      if(!a.supported())break;
      if(lambda<0)lambda=cfg.lm_init_lambda_factor*a.sum.H.diagonal().maxCoeff();
      double nu=2;
      bool stop=true;
      for(int j=0;j<cfg.lm_max_iterations;++j){
        ++z.tries;
        const Vector6 step=(a.sum.H+lambda*Matrix66::Identity()).ldlt().solve(-a.sum.b);
        if(!step.allFinite())throw std::runtime_error("nonfinite step");
        Transform change=Transform::Identity();
        const double r=step.head<3>().norm();
        if(r>0)change.linear()=Eigen::AngleAxisd(r,step.head<3>()/r).toRotationMatrix();
        change.translation()=step.tail<3>();
        const Transform next=z.pose*change;
        const auto b=evaluate(next,false);
        const bool small=(change.linear()-Mat::Identity()).cwiseAbs().maxCoeff()<cfg.rotation_epsilon&&
          change.translation().cwiseAbs().maxCoeff()<cfg.transformation_epsilon;
        const double rho=(a.sum.error_sum-b.sum.error_sum)/step.dot(lambda*step-a.sum.b);
        bool accept=std::isfinite(rho)&&rho>0&&guard(a,b);
        e.trials[e.attempts++]=accept?'A':'R';
        if(accept){
          z.pose=next;++z.accepted;
          lambda*=std::max(1./3,1-std::pow(2*rho-1,3));
          stop=small;break;
        }
        ++z.rejected;if(small)break;
        lambda*=nu;nu*=2;
      }
      if(stop)break;
    }
    auto end=evaluate(z.pose,false);
    z.fine=end.dense.count;z.coarse=end.sum.count-z.fine;
    z.submit=z.accepted>0&&end.supported()&&z.pose.matrix().allFinite();
    return z;
  }
};
}
