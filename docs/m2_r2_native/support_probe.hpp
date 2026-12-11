#pragma once
#include "direction.hpp"

namespace m2native {

struct ReferenceAudit {
  bievr::SupportCounts counts;
  Mat H=Mat::Zero();
  bievr::Vector6 b=bievr::Vector6::Zero();
  size_t n=0;
  double depth_abs_sum=0.;
};

// Offline-only serial audit of actual author matching geometry at a specified pose.
inline ReferenceAudit offline(const bievr::BIEVRMap& map,const bievr::Pointcloud& cloud,const Pose& t){
  ReferenceAudit out;
  for(size_t i=0;i<cloud.size();++i){
    const Vec p=cloud[i],world=t.linear()*p+t.translation();
    auto key=map.hashIndex(world);
    const auto* v=map.getVoxel(key);
    if(!v){
      if(map.nearestVoxel(world,key))v=map.getVoxel(key);
      if(!v){++out.counts.no_chart;continue;}
      ++out.counts.nearest;
    }
    const Vec local=v->T_C_W_*world;
    const double x=local.x()*map.inv_px_size,y=local.y()*map.inv_px_size;
    double h=0,u=0,k=0;
    const bool ok=bievr::sampleValueAndGradient(v,x,y,h,u,k);
    double alt_h=0,alt_u=0,alt_v=0;
    const bool reconstructed=bievr::observedSample(v,x,y,alt_h,alt_u,alt_v,out.counts);
    if(ok!=reconstructed || (ok && (h!=alt_h||u!=alt_u||k!=alt_v)))
      throw std::runtime_error("Instrumented pixel evaluation differs from author");
    if(!ok)continue;
    const double residual=local.z()-h;
    const double weight=std::abs(residual)<=.1?1.:.1/std::abs(residual);
    const Eigen::Matrix3d rotation=v->T_C_W_.linear()*t.linear();
    const Eigen::RowVector3d gradient(-u*map.inv_px_size,-k*map.inv_px_size,1.);
    const Eigen::RowVector3d translated=gradient*rotation;
    bievr::Row6 J;
    J<<-translated*bievr::skew(p),translated;
    out.H.noalias()+=(weight*J.transpose())*J;
    out.b.noalias()+=(weight*J.transpose())*residual;
    out.depth_abs_sum+=std::abs(residual);
    ++out.n;
  }
  return out;
}

struct SupportProbe {
  explicit SupportProbe(const std::string& file):out(file){
    out<<std::setprecision(17)<<"frame,stamp,pose,source,input,valid,nearest,no_chart,out_of_pixels,empty_mask,missing_u,missing_v,"
       "residual_abs_mean,H_relative_error,b_relative_error,branch_counts_match,elapsed_ms\n";
  }

  void row(const Frame& frame,const bievr::BIEVRMap& map,const bievr::Pointcloud& points,const Pose& pose,
           const char* kind,const char* source,const bievr::IterationTrace* expected=nullptr){
    using Clock=std::chrono::steady_clock;
    const auto start=Clock::now();
    const auto a=offline(map,points,pose);
    const double ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    const auto& s=a.counts;
    const auto eq=[&]{
      const auto& c=expected->support;
      return a.n==expected->count&&s.no_chart==c.no_chart&&s.out_of_pixels==c.out_of_pixels&&
        s.empty_mask==c.empty_mask&&s.nearest==c.nearest&&s.missing_u==c.missing_u&&s.missing_v==c.missing_v;
    };
    const double h=expected?(a.H-expected->H).norm()/std::max(1.,expected->H.norm()):missing;
    const double b=expected?(a.b-expected->b).norm()/std::max(1.,expected->b.norm()):missing;
    if(expected&&(!eq()||h>1e-10||b>1e-10))throw std::runtime_error("Independent H/b/support audit failed");
    out<<frame.number<<','<<frame.stamp<<','<<kind<<','<<source<<','<<points.size()<<','<<a.n<<','
       <<s.nearest<<','<<s.no_chart<<','<<s.out_of_pixels<<','<<s.empty_mask<<','<<s.missing_u<<','<<s.missing_v<<','
       <<(a.n?a.depth_abs_sum/a.n:missing)<<','<<h<<','<<b<<','<<(expected?int(eq()):-1)<<','<<ms<<'\n';
  }

  void run(const Session& session,const bievr::Pointcloud& high,const bievr::Pointcloud& selected){
    const auto& f=session.frame;
    const auto& trace=session.trace;
    const auto& map=*trace.map;
    const Vec axis=Vec(.975002,.22058,-.0267369).normalized();
    row(f,map,selected,trace.iterations[0].pose,"seed","ID",&trace.iterations[0]);
    const auto& last=trace.iterations[trace.size-1];
    row(f,map,selected,last.pose,"last_linearization","ID",&last);
    row(f,map,selected,f.fitted,"endpoint","ID");
    row(f,map,high,f.seed,"seed","HR");
    row(f,map,high,f.fitted,"endpoint","HR");
    for(double delta:{-.25,.25}){
      Pose shifted=f.seed;
      shifted.translation()+=delta*axis;
      row(f,map,high,shifted,delta<0?"seed_axis_minus_0.25":"seed_axis_plus_0.25","HR");
    }
    if(const char* p=std::getenv("M2_REFERENCE_FIXTURE")){
      std::ifstream refs(p);
      uint64_t stamp;
      Vec pos;
      while(refs>>stamp>>pos.x()>>pos.y()>>pos.z())if(stamp==f.stamp){
        Pose ref=f.seed;
        ref.translation()=pos;
        row(f,map,high,ref,"conditional_reference_xyz_causal_attitude","HR");
        row(f,map,selected,ref,"conditional_reference_xyz_causal_attitude","ID");
        break;
      }
    }
  }
  std::ofstream out;
};

} // namespace m2native
