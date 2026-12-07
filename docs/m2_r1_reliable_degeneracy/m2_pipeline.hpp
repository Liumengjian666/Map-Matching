#pragma once
#include "m2.hpp"
#include <fstream>
#include <iomanip>

namespace m2 {

inline Information summarize(const std::vector<m1::PointMoment>& points,const std::vector<int>* ids=nullptr) {
  Information result;
  if(ids) for(int id:*ids) result.add(id,points[id].information,points[id].reward);
  else for(std::size_t i=0;i<points.size();++i) result.add(i,points[i].information,points[i].reward);
  return result;
}

struct Observation {
  std::ofstream csv,stats,legacy;
  bool post=false,fine=false,reuse=false;
  std::unique_ptr<t3::FineMap> fm;
  std::vector<m1::PointMoment> donated;
  double capture_ms=0.;
  Observation(const fs::path& out,bool post_check,const std::string& tile,bool reuse_point_stats)
    :post(post_check),fine(!tile.empty()),reuse(reuse_point_stats) {
    csv.open(out/"m2.csv");
    stats.open(out/"m2_matrices.csv");
    legacy.open(out/"m2_legacy.csv");
    csv<<std::setprecision(12)<<"frame,stamp_ns,stage,state,support,hint,n,hits,effective,weight_sum,queries,reused,query_ms,capture_ms,reduce_ms,infer_ms,matrix_ms,joint_dim,t_dim,r_dim,joint_ambiguous,t_ambiguous,r_ambiguous,joint_valid,t_valid,r_valid,t_reliability,r_reliability,t_gap,r_gap,t_spread,r_spread,t_cutoff,r_cutoff,joint_eigen,t_eigen,r_eigen,t_axis,r_axis,t_projector,r_projector,scale_ratio_t_2p5,scale_ratio_t_10,scale_ratio_joint_2p5,scale_ratio_joint_10\n";
    stats<<std::setprecision(10)<<"frame,stage,raw_joint,mean_joint,conditional_translation,conditional_rotation,joint_basis,joint_projector,conditional_t_basis,conditional_r_basis\n";
    legacy<<std::setprecision(12)<<"frame,legacy_native_valid,legacy_native_ratio,legacy_native_axis,legacy_native_eigen,fine_count,fine_ratio,fine_axis,fine_eigen,fine_ms\n";
    if(fine) fm=std::make_unique<t3::FineMap>(tile);
  }

  static void capture(const void* context,const std::vector<m1::PointMoment>& points) {
    const auto start=Clock::now();
    auto& self=*const_cast<Observation*>(static_cast<const Observation*>(context));
    self.donated=points;
    self.capture_ms+=1000*elapsed(start);
  }

  void begin() {
    donated.clear();capture_ms=0.;
    if(reuse) {
      m1::m2_context=this;
      m1::m2_donate=&Observation::capture;
    }
  }

  void end() {
    m1::m2_donate=nullptr;
    m1::m2_context=nullptr;
  }

  void write(int frame,unsigned long long ns,const char* stage,const Pose& pose,
             const std::vector<m1::PointMoment>& points,const std::vector<int>* retained,
             std::size_t queries,bool reused,double query,double capture,bool matrix=true) {
    const auto summarize_start=Clock::now();
    const auto input=summarize(points,retained);
    const auto sum_time=1000*elapsed(summarize_start);
    const auto infer_start=Clock::now();
    const auto result=evaluate(input);
    const double infer_time=1000*elapsed(infer_start);
    const Eigen::Matrix3d R=pose.topLeftCorner<3,3>().cast<double>();
    const auto& t=result.translation;const auto& r=result.rotation;const auto& g=result.global;
    Eigen::Vector3d ta=Eigen::Vector3d::Zero(),ra=Eigen::Vector3d::Zero();
    if(t.valid)ta=R*t.vectors.col(0);
    if(r.valid)ra=R*r.vectors.col(0);
    const auto scaling_start=Clock::now();
    const auto a=evaluate(input,2.5),b=evaluate(input,10.);
    const double scaling=1000*elapsed(scaling_start);
    const auto ratio=[](const auto& dist){
      return dist.valid?dist.values[0]/dist.values[dist.values.size()-1]:-1.;
    };
    const auto serial_start=Clock::now();
    if(matrix){
      stats<<frame<<','<<stage<<',';
      list(stats,input.sum);stats<<',';list(stats,result.mean);stats<<',';
      list(stats,result.marginal.translation);stats<<',';list(stats,result.marginal.rotation);stats<<',';
      list(stats,g.vectors);stats<<',';list(stats,g.projection);stats<<',';
      list(stats,t.vectors);stats<<',';list(stats,r.vectors);stats<<'\n';
    }
    csv<<frame<<','<<ns<<','<<stage<<','<<name(result.state)<<','<<result.support
       <<','<<result.pose_safe_for_reduction_hint<<','<<input.count<<','<<input.hits<<','<<input.effective()<<','<<input.weights
       <<','<<queries<<','<<reused<<','<<query<<','<<capture<<','<<sum_time<<','<<infer_time
       <<','<<scaling+1000*elapsed(serial_start)<<','<<g.dim<<','<<t.dim<<','<<r.dim
       <<','<<g.ambiguous<<','<<t.ambiguous<<','<<r.ambiguous<<','<<g.valid<<','<<t.valid<<','<<r.valid
       <<','<<t.reliability<<','<<r.reliability<<','<<t.gap<<','<<r.gap<<','<<t.rms_split<<','<<r.rms_split
       <<','<<t.cutoff<<','<<r.cutoff<<',';
    list(csv,g.values);csv<<',';list(csv,t.values);csv<<',';list(csv,r.values);csv<<',';
    list(csv,ta);csv<<',';list(csv,ra);csv<<',';
    list(csv,R*t.projection*R.transpose());csv<<',';list(csv,R*r.projection*R.transpose());csv<<',';
    csv<<ratio(a.translation)<<','<<ratio(b.translation)<<','<<ratio(a.global)<<','<<ratio(b.global)<<'\n'<<std::flush;
  }

  void before(int frame,unsigned long long ns,const Pose& prediction,const r2::Matcher& map,
              const Cloud::ConstPtr& cloud,const std::vector<int>& ids,bool has_subset) {
    if(donated.size()==cloud->size()) {
      write(frame,ns,"PRE",prediction,donated,nullptr,0,true,0.,capture_ms);
      if(has_subset) write(frame,ns,"SUBSET",prediction,donated,&ids,0,true,0.,0.);
    } else {
      const auto start=Clock::now();
      const auto moments=map.moments(*cloud,prediction);
      const double q=1000*elapsed(start);
      write(frame,ns,"PRE",prediction,moments,nullptr,cloud->size(),false,q,0.);
      if(has_subset) write(frame,ns,"SUBSET",prediction,moments,&ids,0,true,0.,0.);
    }
  }

  void after(int frame,unsigned long long ns,const Pose& fitted,const r2::Matcher& map,
             const Cloud::ConstPtr& cloud,const Cloud::ConstPtr& raw) {
    if(post) {
      const auto start=Clock::now();
      const auto moments=map.moments(*cloud,fitted);
      const double q=1000*elapsed(start);
      write(frame,ns,"POST",fitted,moments,nullptr,cloud->size(),false,q,0.);
    }
    const auto start=Clock::now();
    t3::FineStats detail;
    if(fine){
      const auto support=t3::voxel(raw,.20);
      detail=t3::geometry(*support,fitted,fm->pairs(*support,fitted));
    }
    const auto native=t10::native_spectrum();
    legacy<<frame<<','<<native.valid<<','<<native.ratio<<',';
    list(legacy,native.axis);legacy<<',';list(legacy,native.eigen);legacy<<',';
    legacy<<detail.count<<','<<detail.ratio<<',';
    list(legacy,detail.axis);legacy<<',';list(legacy,detail.eigen);
    legacy<<','<<(fine?1000*elapsed(start):0.)<<'\n';
  }
};

} // namespace m2
