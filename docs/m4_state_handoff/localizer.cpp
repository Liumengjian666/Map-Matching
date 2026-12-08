#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <vector>
#include <set>
#include <sstream>
#include <unordered_map>

#include <bievr_lio/ls_optimizer.h>
#include <bievr_lio/preprocess.h>
#include <bievr_lio/utils.h>
#include <bievr_ros_common/conversions.h>
#include <hdl_localization/pose_estimator.hpp>
#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Path.h>
#include <pcl/common/transforms.h>
#include <pclomp/ndt_omp.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/UInt64MultiArray.h>
#include <visualization_msgs/Marker.h>
#include <tbb/global_control.h>
#include "m2.hpp"
#include "surface.hpp"
#include <fast_gicp/gicp/fast_vgicp.hpp>

using Clock=std::chrono::steady_clock;
using Stamp=uint64_t;
using Point=pcl::PointXYZI;
using Cloud=pcl::PointCloud<Point>;
using Pose=Eigen::Matrix4f;
using V3=Eigen::Vector3f;
using Registration=pcl::Registration<Point,Point>;
using Tracker=hdl_localization::PoseEstimator;
using LocalPose=bievr::Transform;
constexpr Stamp START=1706671544699506000ULL;
constexpr Stamp OUTBOUND=1706671529700000000ULL;

double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
ros::Time rosTime(Stamp stamp) { ros::Time t; t.fromNSec(stamp); return t; }

#include "m1_cached.hpp"
#include "admission.hpp"
#include "subspace.hpp"
#include "recovery.hpp"

template<typename T> void read(std::istream& s,T* out,size_t n=1) {
  if (!s.read(reinterpret_cast<char*>(out),sizeof(T)*n)) throw std::runtime_error("Truncated sensor/map input");
}
template<typename T> void write(std::ostream& s,const T* in,size_t n=1) {
  s.write(reinterpret_cast<const char*>(in),sizeof(T)*n);
}

struct Sum { uint64_t count=0; Eigen::Vector3d xyz=Eigen::Vector3d::Zero(); };

void centroids(const char* prefix,const char* out) {
  std::ifstream input(prefix,std::ios::binary);
  std::ofstream output(out,std::ios::binary);
  bievr::BIEVRMap map(bievr::BIEVRMap::Config{});
  std::map<size_t,Sum> sums;
  Stamp prior=0;
  size_t frames=0;
  if (!input||!output) throw std::runtime_error("Cannot open centroid inputs");
  while(input.peek()!=EOF){
    Stamp stamp;
    uint32_t stage,n;
    Eigen::Matrix4d p;
    read(input,&stamp);
    read(input,&stage);
    read(input,&n);
    read(input,p.data(),16);
    if (stamp<=prior||stamp>=OUTBOUND||stage||n>300000) throw std::runtime_error("Prefix is not frozen outbound");
    prior=stamp;
    ++frames;
    std::vector<std::array<double,4>> records(n);
    read(input,records.data(),n);
    for (const auto& rec:records) {
      Eigen::Vector3d point=p.topLeftCorner<3,3>()*Eigen::Map<const Eigen::Vector3d>(rec.data())+p.topRightCorner<3,1>();
      auto& bin=sums[map.hashIndex(point)];
      bin.xyz+=point;
      bin.count++;
    }
  }
  if(frames!=2400) throw std::runtime_error("Wrong outbound frame count");
  uint64_t n=sums.size();
  write(output,&n);
  for(const auto& [key,bin]:sums){
    write(output,&key);
    write(output,&bin.count);
    write(output,bin.xyz.data(),3);
  }
  if(!output) throw std::runtime_error("Centroid output failed");
}

std::shared_ptr<const bievr::BIEVRMap> loadBump(const std::string& raster,const std::string& centroid) {
  auto map=std::make_shared<bievr::BIEVRMap>(bievr::BIEVRMap::Config{});
  std::ifstream bins(centroid,std::ios::binary), input(raster,std::ios::binary);
  if (!bins||!input) throw std::runtime_error("Missing frozen height map or centroids");
  std::unordered_map<size_t,Sum> sums;
  uint64_t n;
  read(bins,&n);
  for(uint64_t i=0;i<n;++i){
    size_t key;
    Sum bin;
    read(bins,&key);
    read(bins,&bin.count);
    read(bins,bin.xyz.data(),3);
    sums.emplace(key,bin);
  }
  while(input.peek()!=EOF){
    size_t key;
    int dims[2];
    Eigen::Matrix4d p;
    bievr::Voxel voxel;
    read(input,&key);
    read(input,p.data(),16);
    read(input,dims,2);
    read(input,&voxel.mean_img_dist_);
    if(dims[0]<=0||dims[1]<=0||dims[0]>2048||dims[1]>2048) throw std::runtime_error("Bad frozen raster shape");
    voxel.T_C_W_=LocalPose(p);
    voxel.observed_=true;
    const auto& sum=sums.at(key);
    voxel.num_points_=sum.count;
    voxel.sum_=sum.xyz;
    for(auto* m:{&voxel.bump_img_,&voxel.bump_smoothed_,&voxel.bump_weights_}){
      m->resize(dims[0],dims[1]);
      read(input,m->data(),m->size());
    }
    map->importObservedVoxel(key,std::move(voxel));
  }
  if(map->size()!=42778) throw std::runtime_error("Unexpected frozen raster count");
  return map;
}

Cloud::Ptr loadTarget(const std::string& path) {
  std::ifstream file(path,std::ios::binary);
  std::string line;
  while(std::getline(file,line)&&line!="DATA binary") {}
  if(line!="DATA binary") throw std::runtime_error("Unsupported PCD");
  auto cloud=Cloud::Ptr(new Cloud);
  float xyz[3];
  while(file.read(reinterpret_cast<char*>(xyz),sizeof xyz)){
    Point p;
    p.x=xyz[0];p.y=xyz[1];p.z=xyz[2];p.intensity=0;
    cloud->push_back(p);
  }
  if(cloud->size()!=601555||file.gcount()!=0) throw std::runtime_error("Bad frozen NDT map");
  return cloud;
}

Cloud::Ptr cloudOf(const bievr::Pointcloud& source) {
  auto cloud=Cloud::Ptr(new Cloud);
  cloud->reserve(source.size());
  for (size_t i=0;i<source.size();++i) {
    Point p;
    p.x=source[i].x();p.y=source[i].y();p.z=source[i].z();p.intensity=0;
    cloud->push_back(p);
  }
  return cloud;
}

struct Stats {
  size_t input=0,selected=0,effective=0,coarse=0,fine=0;
  int iterations=0, coarse_iterations=0;
  double select_ms=0,match_ms=0,probe_ms=0, probability=0,step=0;
  int leaves_initial=-1, leaves_final=-1, changes=-1, hits=-1;
  double gradient0=-1,gradient1=-1;
  std::string m2="NOT_RUN";
  int weak_dim=0;
  V3 weak=V3::Zero();
  bool converged=false;
  size_t replaces_initial=0,replaces_final=0,g_queries=0,f_queries=0,trials=0,rejected_support=0;
  size_t fine_chart=0,fine_valid=0,coarse_pairs=0;
  double score_native=0.,score_g=0.;
  double k_info_ms=0.,k_project_ms=0.,k_retained=0.,k_removed=0.;
  std::string k_update="NA";
  bool k_f_would_update=false;
  double k_shadow_dp=-1.,k_shadow_dv=-1.,k_shadow_dba=-1.,k_shadow_dbg=-1.;
  motion::Space k_space;
  double h_screen_ms=0.,h_validate_ms=0.,h_innovation=0.,h_nis=0.,h_effective_fraction=0.;
  size_t h_seed_hits=0,h_end_hits=0,h_m1_selected=0;
  uint64_t ordered_matches=0;
  double frontend_pack_ms=0.,m2_initial_ms=0.,m2_terminal_ms=0.;
  std::string h_attempt="NA",h_result="NA",h_reason="NA",h_end_m2="NA";

};

class Native : public pclomp::NormalDistributionsTransform<Point,Point> {
 public:
  void configure(const Cloud::ConstPtr& target,float resolution,int threads) {
    setResolution(resolution);
    setStepSize(.1);
    setTransformationEpsilon(.01);
    setMaximumIterations(35);
    setNeighborhoodSearchMethod(pclomp::DIRECT7);
    setNumThreads(threads);
    setInputTarget(target);
  }
  m2::Information screen(const Cloud& source,const Pose& pose,
                         std::vector<m1::PointMoment>* moments=nullptr,motion::Information* active=nullptr) const {
    if(moments) moments->resize(source.size());
    std::vector<motion::Mat6> rows_active;
    if(active) rows_active.assign(source.size(),motion::Mat6::Zero());
    const Eigen::Matrix3f Rf=pose.topLeftCorner<3,3>();
    const Eigen::Vector3f tf=pose.topRightCorner<3,1>();
    const Eigen::Matrix3d R=Rf.cast<double>();
    const auto result=tbb::parallel_deterministic_reduce(tbb::blocked_range<size_t>(0,source.size(),256),m2::Information{},
      [&](const auto& rows,m2::Information result) {
        std::vector<TargetGridLeafConstPtr> leaves;
        leaves.reserve(7);
        for(size_t i=rows.begin();i!=rows.end();++i) {
          const auto& point=source[i];
          Point q;
          q.getVector3fMap()=Rf*point.getVector3fMap()+tf;
          Eigen::Matrix3d C=Eigen::Matrix3d::Zero();
          Eigen::Vector3d g=Eigen::Vector3d::Zero();
          double reward=0.;
          target_cells_.getNeighborhoodAtPoint7(q,leaves);
          for(const auto* leaf:leaves){
            const Eigen::Vector3f e=(q.getVector3fMap().cast<double>()-leaf->getMean()).cast<float>();
            const Eigen::Matrix3f Q=leaf->getInverseCov().cast<float>();
            const Eigen::Vector3f r=Q*e;
            const float exponent=std::exp(-.5f*float(gauss_d2_)*e.dot(r));
            const float valid=float(gauss_d2_)*exponent;
            if(!(valid>=0 && valid<=1)) continue;
            const float weight=-gauss_d1_*valid;
            reward+=float(-gauss_d1_*exponent);
            C.noalias()+=double(weight)*Q.cast<double>();
            if(moments) g.noalias()+=double(weight)*r.cast<double>();
          }
          Eigen::Matrix<double,3,6> j;
          j<<R,-R*bievr::skew(point.getVector3fMap().cast<double>())/5.;
          const m2::Mat6 information=j.transpose()*C*j;
          result.add(i,information,reward);
          if(active && reward>0.) rows_active[i]=information;
          if(moments) (*moments)[i]={information,j.transpose()*g,reward};
        }
        return result;
      },[](m2::Information a,const m2::Information& b){
        a.sum+=b.sum;a.count+=b.count;a.hits+=b.hits;
        a.weights+=b.weights;a.weights_squared+=b.weights_squared;
        for(size_t k=0;k<2;++k){a.split[k]+=b.split[k];a.counts[k]+=b.counts[k];}
        return a;
      });
    if(active) for(size_t i=0;i<rows_active.size();++i)
      if(rows_active[i].trace()>0.) active->add(i,rows_active[i]);
    return result;
  }
  surface::Objective surfaceObjective(const bievr::BIEVRMap& map) const {
    return {target_cells_,map,{-gauss_d1_,gauss_d2_}};
  }
  double scoreAt(Cloud::ConstPtr source,const Pose& pose) {
    setInputSource(source);
    Cloud cloud;
    pcl::transformPointCloud(*source,cloud,pose);
    Eigen::Matrix<double,6,1> p=Eigen::Matrix<double,6,1>::Zero(), g;
    Eigen::Matrix<double,6,6> H;
    p.head<3>()=pose.topRightCorner<3,1>().cast<double>();
    p.tail<3>()=pose.topLeftCorner<3,3>().cast<double>().eulerAngles(0,1,2);
    return computeDerivatives(g,H,cloud,p,false);
  }
  void profileQueries(const Cloud& source,const Pose& pose,std::ostream& out) {
    std::vector<TargetGridLeafConstPtr> neighbors;
    double query_ms=0;
    size_t queries=0,pairs=0;
    for (const auto& p:source) {
      Point w=p;
      w.getVector3fMap()=pose.topLeftCorner<3,3>()*p.getVector3fMap()+pose.topRightCorner<3,1>();
      const auto start=Clock::now();
      target_cells_.getNeighborhoodAtPoint7(w,neighbors);
      query_ms+=elapsedMs(start);
      ++queries;
      pairs+=neighbors.size();
    }
    out<<queries<<','<<pairs<<','<<query_ms;
  }

  void inspect(Cloud::ConstPtr source,const Pose& a,const Pose& b,Stats& out) {
    const auto begin=Clock::now();
    auto shape=endpoint(*source,a,true);
    auto end=endpoint(*source,b,false);
    out.leaves_initial=shape.leaves;
    out.leaves_final=end.leaves;
    out.hits=end.hits;
    out.changes=0;
    for(size_t i=0;i<shape.associations.size();++i)
      out.changes+=shape.associations[i]!=end.associations[i];
    out.gradient0=shape.gradient.norm();
    out.gradient1=end.gradient.norm();
    const auto m=m2::evaluate(shape.information);
    out.m2=m2::name(m.state);
    out.weak_dim=m.translation.dim;
    if(m.translation.valid&&m.translation.dim&&!m.translation.ambiguous)
      out.weak=a.topLeftCorner<3,3>()*m.translation.vectors.col(0).cast<float>();
    out.probe_ms=elapsedMs(begin);
  }
 private:
  struct Endpoint {
    std::vector<std::vector<const void*>> associations;
    m2::Information information;
    Eigen::Matrix<double,6,1> gradient=Eigen::Matrix<double,6,1>::Zero();
    size_t leaves=0,hits=0;
  };

  Endpoint endpoint(const Cloud& source,const Pose& pose,bool information) {
    Endpoint result;
    std::set<const void*> unique;
    std::vector<TargetGridLeafConstPtr> neighbors;
    const auto R=pose.topLeftCorner<3,3>().cast<double>().eval();
    for(size_t i=0;i<source.size();++i){
      const Point& p=source[i];
      Point w=p;
      w.getVector3fMap()=pose.topLeftCorner<3,3>()*p.getVector3fMap()+pose.topRightCorner<3,1>();
      target_cells_.getNeighborhoodAtPoint7(w,neighbors);
      Eigen::Matrix3d curvature=Eigen::Matrix3d::Zero();
      Eigen::Vector3d g=Eigen::Vector3d::Zero();
      double reward=0;
      auto& ids=result.associations.emplace_back();
      for(const auto* leaf:neighbors){
        const Eigen::Vector3f offset=(w.getVector3fMap().cast<double>()-leaf->getMean()).cast<float>();
        const Eigen::Matrix3f precision=leaf->getInverseCov().cast<float>();
        const Eigen::Vector3f projected=precision*offset;
        const float b=gauss_d2_;
        const float exponent=std::exp(-.5f*b*offset.dot(projected));
        const float gate=b*exponent;
        if(!(gate>=0.f&&gate<=1.f)) continue;
        ids.push_back(leaf);
        unique.insert(leaf);
        reward+=-gauss_d1_*exponent;
        const double s=-gauss_d1_*gate;
        curvature.noalias()+=s*precision.cast<double>();
        g.noalias()+=s*projected.cast<double>();
      }
      std::sort(ids.begin(),ids.end(),std::less<const void*>());
      result.hits+=!ids.empty();
      Eigen::Matrix<double,3,6> j;
      j<<R,-R*bievr::skew(p.getVector3fMap().cast<double>())/5.;
      if(information) result.information.add(i,j.transpose()*curvature*j,reward);
      result.gradient.noalias()+=j.transpose()*g;
    }
    result.leaves=unique.size();
    return result;
  }
};

bievr::Pointcloud voxelBudget(const bievr::Pointcloud& high,size_t budget) {
  bievr::Pointcloud chosen=high;
  double lo=.1,hi=2.;
  for(int k=0;k<14;++k){
    const double leaf=(lo+hi)*.5;
    bievr::Pointcloud trial;
    bievr::voxelDownsample(high,trial,leaf);
    if(trial.size()>=budget){chosen=std::move(trial);lo=leaf;}
    else hi=leaf;
  }
  bievr::Pointcloud points;
  for(size_t k=0;k<budget;++k) points.push_back(chosen[k*chosen.size()/budget]);
  return points;
}

class Matcher : public Registration {
 public:
  Matcher(char method,const Cloud::ConstPtr& target,std::shared_ptr<const bievr::BIEVRMap> bump,
          Native& ndt,Native* coarse,const Pose& map_from_filter=Pose::Identity(),
          fast_gicp::FastVGICP<Point,Point>* vg=nullptr)
      : arm(method),map(std::move(bump)),native(ndt),coarse_ndt(coarse),map_from_filter(map_from_filter),vgicp(vg) {
    setInputTarget(target);
  }

  char arm;
  Stats stats;
  bievr::Pointcloud high,coarse_points,fine_points;
  size_t peer_budget=0;
  bool inspect_now=false;
  bool observations=true;
  std::ofstream* query_trace=nullptr;
  size_t frame_number=0;
  std::ostream* trials_output=nullptr;
  bool h_m1=false;
  Eigen::MatrixXf h_pred_cov;
  Pose k_candidate=Pose::Identity();
  recovery::Risk risk;
  pcl::search::KdTree<Point> recovery_index;
  Stamp scan_stamp=0;
  V3 recovery_velocity=V3::Zero();
  std::vector<recovery::Evidence> past;
  bievr::Pointcloud recovery_points;
  std::ostream* candidate_log=nullptr;
  std::ostream* recovery_log=nullptr;

 protected:
  void computeTransformation(Cloud& aligned,const Matrix4& filter_guess) override {
    const Pose guess=map_from_filter*filter_guess;
    stats={};
    stats.input=high.size();
    if(arm=='H'||arm=='K'||arm=='R'||arm=='J'){
      runFrontend(aligned,filter_guess,guess);
      return;
    }
    const auto sample=Clock::now();
    const LocalPose seed(guess.cast<double>());
    bievr::Pointcloud chosen;
    coarse_points=bievr::Pointcloud();
    fine_points=bievr::Pointcloud();
    if(arm=='D'||arm=='F'||arm=='G'){
      bievr::sampleInformed(*map,seed,high,coarse_points,fine_points,.1,300);
      chosen=fine_points+coarse_points;
    }else if(arm=='C'){
      if(!peer_budget)throw std::runtime_error("C requires contemporaneous D point budget");
      chosen=voxelBudget(high,peer_budget);
      coarse_points=chosen;
    }else{
      chosen=high;
      if(arm=='E') fine_points=chosen;
      else coarse_points=chosen;
    }
    stats.selected=chosen.size();
    stats.coarse=coarse_points.size();
    stats.fine=fine_points.size();
    const auto source=cloudOf(chosen);
    stats.select_ms=elapsedMs(sample);
    const auto match=Clock::now();
    final_transformation_=guess;
    bool use_native=false;
    if(arm=='G'){
      const auto objective=native.surfaceObjective(*map);
      std::ostringstream trials_buffer;
      const auto fit=objective.optimize(chosen,seed,trials_output?&trials_buffer:nullptr);
      if(trials_output) {
        std::istringstream rows(trials_buffer.str());
        for(std::string line;std::getline(rows,line);) *trials_output <<frame_number<<','<<line<<'\n';
      }
      stats.replaces_initial=fit.initial.replaced;
      stats.replaces_final=fit.final.replaced;
      stats.g_queries=fit.total_coarse_queries;
      stats.f_queries=fit.total_fine_queries;
      stats.trials=fit.trials;
      stats.rejected_support=fit.rejected_support;
      stats.fine_chart=fit.final.chart;
      stats.fine_valid=fit.final.valid;
      stats.coarse_pairs=fit.final.leaf_pairs;
      stats.score_native=fit.final.native;
      stats.score_g=fit.final.reward;
      if(fit.initial.replaced) {
        final_transformation_=fit.pose.matrix().cast<float>();
        stats.iterations=fit.iterations;
        stats.effective=fit.final.direct;
        stats.converged=stats.effective>0 && final_transformation_.allFinite();
      } else use_native=true;
    }
    if(arm=='V'){
      vgicp->setInputSource(source);
      vgicp->align(aligned,guess);
      final_transformation_=vgicp->getFinalTransformation();
      stats.converged=vgicp->hasConverged();
    } else if(arm=='E'||arm=='F'||arm=='P'||arm=='I'){
      stats.iterations=-1;
      bievr::RegistrationConfig config;
      if(arm=='P') config.img_residual=config.img_jacobian=false;
      if(arm=='I') config.img_jacobian=false;
      bievr::LsqRegistration solve(*map,chosen,config);
      const auto fit=solve.computeTransformation(seed);
      final_transformation_=fit.matrix().cast<float>();
      stats.effective=solve.numEffectivePoints();
      stats.converged=stats.effective>0&&final_transformation_.allFinite();
    }else if(arm!='G'||use_native){
      Pose initial=guess;
      bool coarse_converged=true;
      native.setMaximumIterations(arm=='B'?25:35);
      if(arm=='B') {
        Cloud discard;
        coarse_ndt->setMaximumIterations(25);
        coarse_ndt->setInputSource(source);
        coarse_ndt->align(discard,guess);
        stats.coarse_iterations=coarse_ndt->getFinalNumIteration();
        coarse_converged=coarse_ndt->hasConverged();
        if(coarse_ndt->getFinalTransformation().allFinite()) initial=coarse_ndt->getFinalTransformation();
      }
      native.setInputSource(source);
      native.align(aligned,initial);
      final_transformation_=native.getFinalTransformation();
      stats.iterations=native.getFinalNumIteration();
      stats.converged=coarse_converged&&native.hasConverged();
      stats.probability=native.getTransformationProbability();
      stats.step=native.getLastIncrementalTransformation().topRightCorner<3,1>().norm();
    }
    stats.match_ms=elapsedMs(match);
    if(query_trace && inspect_now) {
      auto& trace=*query_trace;
      trace<<arm<<','<<frame_number<<',';
      if(arm=='E'||arm=='F') {
        size_t hits=0;
        double time=0;
        for(size_t i=0;i<chosen.size();++i) {
          const bievr::Point w=seed*chosen[i];
          const auto start=Clock::now();
          size_t key=map->hashIndex(w);
          const auto* voxel=map->getVoxel(key);
          if(!voxel&&map->nearestVoxel(w,key)) voxel=map->getVoxel(key);
          time+=elapsedMs(start);
          hits+=voxel!=nullptr;
        }
        trace<<chosen.size()<<','<<hits<<','<<time<<",bump";
      } else {
        native.profileQueries(*source,guess,trace);
        trace<<",direct7";
      }
      trace<<'\n';
    }
    if(inspect_now) native.inspect(source,guess,final_transformation_.allFinite()?final_transformation_:guess,stats);
    converged_=stats.converged;
    observations=final_transformation_.allFinite() && ((arm=='A'||arm=='C'||arm=='D'||use_native)||stats.converged);
    if(!final_transformation_.allFinite()) final_transformation_=guess;
    final_transformation_=map_from_filter.transpose()*final_transformation_;
    pcl::transformPointCloud(*input_,aligned,final_transformation_);
  }
 private:
  size_t fineSupport(const bievr::Pointcloud& source,const LocalPose& pose) const {
    return tbb::parallel_deterministic_reduce(tbb::blocked_range<size_t>(0,source.size(),256),size_t(0),
      [&](const auto& rows,size_t valid){
        for(size_t i=rows.begin();i!=rows.end();++i){
          const Eigen::Vector3d point=pose*source[i];
          size_t hash=map->hashIndex(point);
          const auto* v=map->getVoxel(hash);
          if(!v && map->nearestVoxel(point,hash)) v=map->getVoxel(hash);
          if(v){
            const Eigen::Vector3d x=v->T_C_W_*point;
            double height;
            valid+=bievr::getSubPixelValue(v,x.x()*map->inv_px_size,x.y()*map->inv_px_size,height);
          }
        }
        return valid;
      },std::plus<size_t>{});
  }

  motion::Information fineInformation(const bievr::Pointcloud& source,const LocalPose& fitted,
                                      const LocalPose& seed) const {
    const Eigen::Matrix3d WU=map_from_filter.topLeftCorner<3,3>().cast<double>();
    return tbb::parallel_deterministic_reduce(tbb::blocked_range<size_t>(0,source.size(),256),motion::Information{},
      [&](const auto& rows,motion::Information acc){
        for(size_t i=rows.begin();i!=rows.end();++i){
          const Eigen::Vector3d p=source[i], x=fitted*p;
          size_t hash=map->hashIndex(x);
          const auto* v=map->getVoxel(hash);
          if(!v && map->nearestVoxel(x,hash)) v=map->getVoxel(hash);
          if(!v) continue;
          const Eigen::Vector3d y=v->T_C_W_*x;
          double h,du=0.,dv=0.;
          const double scale=map->inv_px_size;
          if(!bievr::sampleValueAndGradient(v,y.x()*scale,y.y()*scale,h,du,dv)) continue;
          const Eigen::RowVector3d b=Eigen::RowVector3d(-scale*du,-scale*dv,1.)*v->T_C_W_.linear();
          const double abs_residual=std::abs(y.z()-h);
          if(!std::isfinite(abs_residual)||!b.allFinite()) continue;
          const double weight=abs_residual>.1?.1/abs_residual:1.;
          Eigen::Matrix<double,1,6> J;
          J<<b*WU,-b*bievr::skew((fitted.linear()*p).eval())*seed.linear()/5.;
          acc.add(i,weight*J.transpose()*J);
        }
        return acc;
      },[](motion::Information a,const motion::Information& b){return a.merge(b);});
  }

  motion::Space nativeSpace(motion::Information info,const Pose& fitted,const Pose& seed) {
    const auto R=fitted.topLeftCorner<3,3>().cast<double>();
    motion::Mat6 T=motion::Mat6::Zero();
    T.topLeftCorner<3,3>()=R.transpose()*map_from_filter.topLeftCorner<3,3>().cast<double>();
    T.bottomRightCorner<3,3>()=R.transpose()*seed.topLeftCorner<3,3>().cast<double>();
    for(auto& block:info.split) block=(T.transpose()*block*T).eval();
    return motion::describe(info);
  }

  void tryRecovery(const Pose& filter_guess, const LocalPose& seed, const bievr::Pointcloud& chosen, Pose& fitted) {
    using namespace recovery;
    const auto start=Clock::now();
    const LocalPose baseline(fitted.cast<double>());
    const double shift=(baseline.translation()-seed.translation()).norm();
    std::string reason=risk.observe(double(stats.effective)/std::max<size_t>(1,chosen.size()),
                                    stats.h_nis,shift,stats.converged);
    const bool diagnostic_mode=std::getenv("M6_FIXED_DIAGNOSTIC")!=nullptr;
    static const std::set<size_t> diagnostic_frames{2524,2531,2540,2548,2557,2568,2593,2611};
    const bool diagnostic=diagnostic_mode && diagnostic_frames.count(frame_number);
    if(diagnostic_mode&&!diagnostic)return;
    if(!diagnostic && (reason=="F_STABLE"||!risk.allow(scan_stamp)))return;
    if(diagnostic)reason="FIXED_SHADOW";
    risk.last_bank=scan_stamp;
    double single_ms=0.,past_ms=0.,refine_ms=0.,guard_ms=0.;
    size_t slots=0,modes=0;
    std::string outcome="NO_RELIABLE_AXIS";
    const auto record=[&] {
      if(recovery_log) *recovery_log<<std::setprecision(17)<<frame_number<<','<<scan_stamp<<','<<reason<<','<<outcome<<','
        <<past.size()<<','<<slots<<','<<modes<<','<<single_ms<<','<<past_ms<<','<<refine_ms<<','<<guard_ms<<','<<elapsedMs(start)<<'\n';
    };
    const auto axis=searchAxis(recovery_index,getInputTarget(),seed,stats.weak,recovery_velocity);
    if(!axis){record();return;}
    if(recovery_points.size()<minimum || !baseline.matrix().allFinite()){outcome="NO_SOURCE_OR_BASELINE";record();return;}
    const auto log=[&](const char* stage,const Candidate& c) {
      if(!candidate_log)return;
      const auto& t=c.pose.translation();
      *candidate_log<<std::setprecision(17)<<frame_number<<','<<scan_stamp<<','<<stage<<','<<c.slot<<','
        <<t.x()<<','<<t.y()<<','<<t.z()<<','<<axis->x()<<','<<axis->y()<<','<<axis->z()<<','
        <<c.now.support<<','<<c.now.loss<<','<<c.viable<<','<<c.temporal<<','<<c.temporal_viable<<','
        <<c.historical[0].support<<','<<c.historical[0].loss<<','<<c.historical[1].support<<','<<c.historical[1].loss<<'\n';
    };
    std::vector<Candidate> bank;
    for(int k=-half_slots;k<=half_slots;++k){
      bank.push_back(slotAt(baseline,seed,*axis,k));
      score(bank.back(),*map,recovery_points,past,single_ms,past_ms);
      log("SLOT",bank.back());
    }
    slots=bank.size();
    Candidate base;
    base.pose=baseline;
    score(base,*map,recovery_points,past,single_ms,past_ms);
    log("BASE",base);
    std::set<size_t> selected;
    for(bool temporal:{false,true})for(size_t i:peaks(bank,temporal))selected.insert(i);
    std::vector<Candidate> fitted_modes{base};
    for(size_t i:selected){
      auto mode=bank[i];
      const auto fit_start=Clock::now();
      bievr::LsqRegistration optimize(*map,recovery_points);
      mode.pose=optimize.computeTransformation(mode.pose);
      refine_ms+=elapsedMs(fit_start);
      score(mode,*map,recovery_points,past,single_ms,past_ms);
      const bool legal=bounded(mode.pose,seed,*axis) && optimize.numEffectivePoints()>0;
      mode.viable &= legal;
      mode.temporal_viable &= legal;
      log("REFINED",mode);
      if(!legal || !mode.viable)continue;
      const auto equivalent=std::find_if(fitted_modes.begin(),fitted_modes.end(),
        [&](const auto& known){return !distinct(mode,known);});
      if(equivalent==fitted_modes.end())fitted_modes.push_back(mode);
      else if((equivalent->pose.translation()-base.pose.translation()).norm()>=spacing &&
              mode.temporal<equivalent->temporal) *equivalent=mode;
    }
    modes=fitted_modes.size();
    const auto best=[&](bool temporal)->const Candidate*{
      const Candidate* winner=nullptr;
      for(const auto& c:fitted_modes) {
        if(temporal?!c.temporal_viable:!c.viable)continue;
        if(!winner || (temporal?c.temporal<winner->temporal:c.now.loss<winner->now.loss))winner=&c;
      }
      return winner;
    };
    const Candidate* one=best(false);
    const Candidate* winner=best(true);
    if(one)log("TOP_SINGLE",*one);
    if(winner)log("TOP_TEMPORAL",*winner);
    const auto guard_start=Clock::now();
    outcome="NO_TEMPORAL_ALTERNATIVE";
    if(winner && distinct(*winner,base)){
      const bool beats_base=winner->now.loss < base.now.loss &&
                            winner->historical[0].loss < base.historical[0].loss &&
                            winner->historical[1].loss < base.historical[1].loss;
      const bool unique=std::none_of(fitted_modes.begin(),fitted_modes.end(),[&](const auto& q){
        return &q!=winner && q.temporal_viable && q.temporal<=winner->temporal+1e-9;
      });
      outcome="TEMPORAL_AMBIGUOUS";
      if(beats_base && unique){
        bievr::LsqRegistration verify(*map,chosen);
        const LocalPose final_pose=verify.computeTransformation(winner->pose);
        Candidate final_candidate;
        final_candidate.slot=winner->slot;
        final_candidate.pose=final_pose;
        score(final_candidate,*map,recovery_points,past,single_ms,past_ms);
        const Score final=heightScore(*map,chosen,final_pose);
        const Score original=heightScore(*map,chosen,baseline);
        const Pose attempt=final_pose.matrix().cast<float>();
        const double nis=frontend::innovation(filter_guess,(map_from_filter.transpose()*attempt).eval(),h_pred_cov);
        log("FINAL_RECHECK",final_candidate);
        if(nis>frontend::chi2_6_99)outcome="OUTSIDE_NATIVE_ADMISSION";
        else if(verify.numEffectivePoints()<=0 || !bounded(final_pose,seed,*axis) ||
                !final_candidate.temporal_viable || final.support<std::max<size_t>(minimum,original.support) ||
                final.loss>=original.loss || final_candidate.now.loss>=base.now.loss ||
                final_candidate.historical[0].loss>=base.historical[0].loss ||
                final_candidate.historical[1].loss>=base.historical[1].loss ||
                (final_pose.translation()-winner->pose.translation()).norm()>=spacing)
          outcome="FINAL_RECHECK_FAILED";
        else if(diagnostic)outcome="SHADOW_ELIGIBLE";
        else{
          outcome="RECOVERY_ADMITTED";
          fitted=attempt;
          stats.converged=true;
          stats.effective=final.support;
          stats.h_nis=nis;
          stats.h_reason=outcome;
          risk.pending=false;
        }
      }
    }
    guard_ms=elapsedMs(guard_start);
    record();
  }

  static uint64_t hashMatchOrder(const bievr::Pointcloud& points) {
    uint64_t hash=14695981039346656037ULL;
    for(size_t i=0;i<points.size();++i){
      for(int j=0;j<3;++j){
        const double coordinate=points[i](j);
        uint64_t bits;
        std::memcpy(&bits,&coordinate,sizeof(bits));
        hash=(hash^bits)*1099511628211ULL;
      }
    }
    return hash;
  }

  void runFrontend(Cloud& aligned,const Pose& filter_guess,const Pose& guess) {
    const LocalPose seed(guess.cast<double>());
    auto started=Clock::now();
    const auto full=cloudOf(high);
    stats.frontend_pack_ms=elapsedMs(started);
    const auto begin=Clock::now();
    std::vector<m1::PointMoment> moments;
    const auto raw=native.screen(*full,guess,h_m1?&moments:nullptr);
    const auto initial_start=Clock::now();
    const auto initial=m2::evaluate(raw);
    stats.m2_initial_ms=elapsedMs(initial_start);
    stats.m2=m2::name(initial.state);
    stats.weak_dim=initial.translation.dim;
    if(initial.translation.valid&&initial.translation.dim&&!initial.translation.ambiguous)
      stats.weak=guess.topLeftCorner<3,3>()*initial.translation.vectors.col(0).cast<float>();
    stats.h_seed_hits=raw.hits;
    stats.h_effective_fraction=raw.fraction();
    stats.h_screen_ms=elapsedMs(begin);
    coarse_points=bievr::Pointcloud();
    fine_points=bievr::Pointcloud();
    Pose fitted=guess;
    recovery_points.clear();
    if(initial.pose_safe_for_reduction_hint) {
      if(arm=='R')risk.normal();
      stats.h_attempt="NDT";
      Cloud::ConstPtr chosen=full;
      const auto select=Clock::now();
      if(h_m1){
        const auto subset=m1::select(moments,full,"M1",.5,7,true);
        chosen=subset.selected;
        if(!subset.fallback) stats.h_m1_selected=chosen->size();
      }
      stats.select_ms=elapsedMs(select);
      stats.coarse=stats.selected=chosen->size();
      coarse_points.resize(chosen->size());
      for(size_t i=0;i<chosen->size();++i) coarse_points[i]=(*chosen)[i].getVector3fMap().cast<double>();
      if(arm=='J' && std::getenv("M7_AUDIT"))stats.ordered_matches=hashMatchOrder(coarse_points);
      const auto match=Clock::now();
      native.setMaximumIterations(35);
      native.setInputSource(chosen);
      native.align(aligned,guess);
      fitted=native.getFinalTransformation();
      stats.iterations=native.getFinalNumIteration();
      stats.probability=native.getTransformationProbability();
      stats.match_ms=elapsedMs(match);
      const auto verify=Clock::now();
      if(fitted.allFinite()){
        const Eigen::Matrix3f relative=guess.topLeftCorner<3,3>().transpose()*fitted.topLeftCorner<3,3>();
        const double translation=(fitted.topRightCorner<3,1>()-guess.topRightCorner<3,1>()).norm();
        stats.h_innovation=std::hypot(translation,5.*Eigen::AngleAxisf(relative).angle());
        motion::Information info;
        const auto end=native.screen(*full,fitted,nullptr,arm=='K'&&chosen==full?&info:nullptr);
        const auto terminal_start=Clock::now();
        const auto certified=m2::evaluate(end);
        stats.m2_terminal_ms=elapsedMs(terminal_start);
        stats.h_end_m2=m2::name(certified.state);
        stats.h_end_hits=end.hits;
        stats.effective=end.hits;
        stats.h_nis=frontend::innovation(filter_guess,(map_from_filter.transpose()*fitted).eval(),h_pred_cov);
        stats.converged=native.hasConverged() && certified.pose_safe_for_reduction_hint &&
            stats.h_nis<=frontend::chi2_6_99;
        if(arm=='K' && stats.converged) {
          const auto observability_start=Clock::now();
          if(chosen!=full) native.screen(*chosen,fitted,nullptr,&info);
          stats.k_space=nativeSpace(info,fitted,guess);
          stats.k_info_ms=elapsedMs(observability_start);
        }
      }
      stats.h_reason=stats.converged?"NDT_CHECKS_PASSED":"NDT_UNCERTIFIED";
      stats.h_validate_ms=elapsedMs(verify);
    } else {
      stats.h_attempt="F";
      const auto select=Clock::now();
      bievr::sampleInformed(*map,seed,high,coarse_points,fine_points,.1,300);
      const auto chosen=fine_points+coarse_points;
      stats.coarse=coarse_points.size();
      stats.fine=fine_points.size();
      stats.selected=chosen.size();
      stats.select_ms=elapsedMs(select);
      const auto match=Clock::now();
      stats.iterations=-1;
      if(arm=='J' && std::getenv("M7_AUDIT"))stats.ordered_matches=hashMatchOrder(chosen);
      bievr::LsqRegistration solve(*map,chosen);
      const auto candidate=solve.computeTransformation(seed);
      fitted=candidate.matrix().cast<float>();
      stats.match_ms=elapsedMs(match);
      const auto verify=Clock::now();
      if(fitted.allFinite()) stats.effective=fineSupport(chosen,candidate);
      stats.h_nis=frontend::innovation(filter_guess,(map_from_filter.transpose()*fitted).eval(),h_pred_cov);
      stats.k_f_would_update=fitted.allFinite() && solve.numEffectivePoints()>0;
      const bool supported=fitted.allFinite() && solve.numEffectivePoints()>0 && stats.effective>=250;
      stats.converged=supported && stats.h_nis<=frontend::chi2_6_99;
      stats.h_reason=stats.converged?"F_FINAL_SUPPORTED":(supported?"F_INNOVATION":"F_INSUFFICIENT_SUPPORT");
      if(arm=='K' && stats.converged) {
        const auto observability_start=Clock::now();
        stats.k_space=motion::describe(fineInformation(chosen,candidate,seed));
        stats.k_info_ms=elapsedMs(observability_start);
      }
      if(arm=='R'){
        recovery_points=recovery::pool(chosen);
        tryRecovery(filter_guess,seed,chosen,fitted);
      }
      stats.h_validate_ms=elapsedMs(verify);
    }
    k_candidate=map_from_filter.transpose()*fitted;
    converged_=observations=stats.converged;
    stats.h_result=observations?stats.h_attempt:"NO_RELIABLE_MAP";
    final_transformation_=observations?(map_from_filter.transpose()*fitted).eval():filter_guess;
    pcl::transformPointCloud(*input_,aligned,final_transformation_);
  }

  std::shared_ptr<const bievr::BIEVRMap> map;
  Native& native;
  Native* coarse_ndt;
  Pose map_from_filter;
  fast_gicp::FastVGICP<Point,Point>* vgicp;
};

bool mapAdmission(Tracker& tracker,Matcher& matcher,const Pose& prediction,const Pose& matched) {
  if(matcher.arm!='K')return matcher.observations;
  auto& stats=matcher.stats;
  static const std::set<size_t> fixed{0,40,75,140,2524,2548,2557,2605};
  if(fixed.count(matcher.frame_number) && stats.k_f_would_update) {
    const Eigen::VectorXf change=tracker.hypotheticalFullMap(matcher.k_candidate)-tracker.logged_mean();
    stats.k_shadow_dp=change.head<3>().norm();
    stats.k_shadow_dv=change.segment<3>(3).norm();
    stats.k_shadow_dba=change.segment<3>(10).norm();
    stats.k_shadow_dbg=change.segment<3>(13).norm();
  }
  if(!matcher.observations){stats.k_update="NO_H_OBSERVATION";return false;}
  const auto& space=stats.k_space;
  if(space.rank==0){stats.k_update="REJECT_ZERO_RANK";return false;}
  if(space.rank==6){stats.k_update="NATIVE_FULL";return true;}
  const auto begin=Clock::now();
  const Eigen::Quaterniond q0=Eigen::Quaterniond(prediction.topLeftCorner<3,3>().cast<double>()).normalized();
  Eigen::Quaterniond q1(matched.topLeftCorner<3,3>().cast<double>());
  q1.normalize();
  if(q0.dot(q1)<0.)q1.coeffs()*=-1.;
  motion::Vec6 d;
  d.head<3>()=(matched.topRightCorner<3,1>()-prediction.topRightCorner<3,1>()).cast<double>();
  d.tail<3>()=10*(q0.conjugate()*q1).vec();
  const Eigen::MatrixXd basis=space.basis.leftCols(space.rank);
  stats.k_retained=(basis.transpose()*d).norm();
  stats.k_removed=(d-basis*(basis.transpose()*d)).norm();
  stats.k_update=tracker.correctProjectedMap(prediction,matched,basis.cast<float>())?"PROJECTED":"REJECT_INVALID_POSTERIOR";
  stats.k_project_ms=elapsedMs(begin);
  // A partial update was already submitted, or explicitly rejected. Suppress the native update.
  return false;
}

struct Imu {Stamp t; V3 acc,gyro;};
struct Motion {Stamp t; V3 p; Eigen::Quaternionf q;};
struct Scan {
  Stamp first,last;
  double convert_ms;
  struct Return {V3 point;Stamp time;};
  std::vector<Return> returns;
};

Scan convert(const livox_ros_driver::CustomMsg& msg) {
  const auto started=Clock::now();
  bievr::StampedIntensityPointcloud raw;
  if(!bievr::msgToPointcloud(msg,1,raw)) return {};
  Scan scan{raw.stamp,raw.end_stamp,0,{}};
  scan.returns.reserve(raw.size());
  const auto times=raw.times();
  const V3 ext(.04165,.02326,-.0284);
  for(size_t i=0;i<raw.size();++i){
    const Eigen::Vector3d lidar=raw[i].head<3>();
    const double range2=lidar.squaredNorm();
    if(range2<.25 || range2>40000 || !lidar.allFinite()) continue;
    scan.returns.push_back({lidar.cast<float>()+ext,raw.stamp+bievr::sToNs(times(0,i))});
  }
  scan.convert_ms=elapsedMs(started);
  return scan;
}

struct Branch {
  Registration::Ptr registration;
  Matcher& matcher;
  std::unique_ptr<Tracker> tracker;
  std::deque<Motion> history;
  std::ofstream stream;
  Stamp predicted=0;
  recovery::History recovery_history;

  Branch(Registration::Ptr r,Matcher& m,std::unique_ptr<Tracker> t,
         std::deque<Motion> h,Stamp stamp,const std::string& file)
      : registration(std::move(r)),matcher(m),tracker(std::move(t)),history(std::move(h)),
        stream(file),predicted(stamp) {
    if(!stream) throw std::runtime_error("Cannot write result");
    stream<<std::setprecision(17)<<"frame,stamp_ns,x,y,z,qx,qy,qz,qw,match_x,match_y,match_z,corrections,"
      "input,selected,effective,selected_coarse,selected_fine,iter,coarse_iter,last_step_m,converged,probability,convert_ms,"
      "predict_ms,deskew_ms,select_ms,match_ms,ndt_probe_ms,ukf_wrapper_ms,core_ms,callback_wall_ms,lag_ms,"
      "leaves_initial,leaves_final,association_changes,supported_endpoint,gradient0,gradient1,m2,m2_dim,axis_x,axis_y,axis_z,pred_x,pred_y,pred_z,pred_vx,pred_vy,pred_vz,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz,replaces_initial,replaces_final,coarse_queries,fine_queries,trials,rejected_support,fine_chart,fine_valid,coarse_pairs,score_native,score_g,h_attempt,h_result,h_reason,h_end_m2,h_screen_ms,h_validate_ms,h_innovation,h_nis,h_seed_hits,h_end_hits,h_effective_fraction,h_m1_selected,k_rank,k_support,k_split,k_e0,k_e1,k_e2,k_e3,k_e4,k_e5,k_update,k_info_ms,k_projection_ms,k_retained,k_removed,k_delta_p,k_delta_v,k_delta_ba,k_delta_bg,k_weak_tx,k_weak_ty,k_weak_tz,k_f_would_update,same_state_f_dpos,same_state_f_dvel,same_state_f_dba,same_state_f_dbg,ordered_matches,frontend_pack_ms,m2_initial_ms,m2_terminal_ms,ros_publish_ms\n";
  }

  void remember(Stamp time) {
    history.push_back({time,tracker->pos(),tracker->quat().normalized()});
    while(history.size()>2&&history[1].t+300000000ULL<time)history.pop_front();
    predicted=time;
  }
  void predict(const Imu& imu) {
    if(imu.t<=predicted) return;
    tracker->predict(rosTime(imu.t),imu.acc,imu.gyro);
    remember(imu.t);
  }

  bievr::Pointcloud deskew(const Scan& scan) const {
    bievr::Pointcloud points;
    points.resize(scan.returns.size());
    auto cursor=history.begin();
    const auto& finish=history.back();
    const Eigen::Matrix3f end_inverse=finish.q.toRotationMatrix().transpose();
    for(size_t i=0;i<scan.returns.size();++i){
      const auto& beam=scan.returns[i];
      while(cursor!=history.begin()&&beam.time<cursor->t)--cursor;
      while(std::next(cursor)!=history.end()&&std::next(cursor)->t<beam.time)++cursor;
      const auto next=std::next(cursor);
      const float w=next==history.end()?0.f:
         std::clamp(float(double(beam.time)-double(cursor->t))/float(next->t-cursor->t),0.f,1.f);
      V3 world=cursor->q*beam.point+cursor->p;
      if(next!=history.end()) world=cursor->q.slerp(w,next->q)*beam.point+(1.f-w)*cursor->p+w*next->p;
      points[i]=(end_inverse*(world-finish.p)).cast<double>();
    }
    return points;
  }
};

geometry_msgs::Pose poseMessage(const Pose& matrix) {
  Eigen::Quaternionf q(matrix.topLeftCorner<3,3>());
  geometry_msgs::Pose p;
  p.position.x=matrix(0,3);p.position.y=matrix(1,3);p.position.z=matrix(2,3);
  p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();
  return p;
}

sensor_msgs::PointCloud2 message(const Cloud& cloud,Stamp stamp,const Pose& transform) {
  sensor_msgs::PointCloud2 msg;
  msg.header.stamp=rosTime(stamp);msg.header.frame_id="map";
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1,"xyz");
  modifier.resize(cloud.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
  for(const auto& point:cloud){
    const V3 p=transform.topLeftCorner<3,3>()*point.getVector3fMap()+transform.topRightCorner<3,1>();
    *x=p.x();*y=p.y();*z=p.z();++x;++y;++z;
  }
  return msg;
}

struct View {
  ros::Publisher map,scan,coarse,fine,initial,prediction,match,path,weak,status,valid;
  nav_msgs::Path poses;
  size_t count=0;
  Pose map_from_filter=Pose::Identity();
  View(ros::NodeHandle& node,const Cloud& target) {
    map=node.advertise<sensor_msgs::PointCloud2>("m4/map",1,true);
    scan=node.advertise<sensor_msgs::PointCloud2>("m4/scan",1);
    coarse=node.advertise<sensor_msgs::PointCloud2>("m4/coarse",1);
    fine=node.advertise<sensor_msgs::PointCloud2>("m4/fine",1);
    initial=node.advertise<geometry_msgs::PoseStamped>("m4/initial_pose",1,true);
    prediction=node.advertise<geometry_msgs::PoseStamped>("m4/imu_prediction",2);
    match=node.advertise<geometry_msgs::PoseStamped>("m4/match",2);
    valid=node.advertise<visualization_msgs::Marker>("m4/observation",2);

    path=node.advertise<nav_msgs::Path>("m4/path",2,true);
    weak=node.advertise<visualization_msgs::Marker>("m4/weak_axis",2);
    status=node.advertise<std_msgs::UInt64MultiArray>("m4/io",10);
    map.publish(message(target,0,Pose::Identity()));
    poses.header.frame_id="map";
  }
  void publish(const Branch& b,Stamp stamp,size_t backlog,size_t input,
               const Pose& predicted_pose,size_t corrections) {
    auto& m=b.matcher;
    const Pose post=map_from_filter*b.tracker->matrix();
    if(scan.getNumSubscribers()) scan.publish(message(*cloudOf(m.high),stamp,post));
    if(coarse.getNumSubscribers()) coarse.publish(message(*cloudOf(m.coarse_points),stamp,post));
    if(fine.getNumSubscribers()) fine.publish(message(*cloudOf(m.fine_points),stamp,post));
    geometry_msgs::PoseStamped p;
    p.header.frame_id="map";p.header.stamp=rosTime(stamp);
    p.pose=poseMessage(predicted_pose);
    prediction.publish(p);
    p.pose=poseMessage(map_from_filter*m.getFinalTransformation());
    match.publish(p);
    visualization_msgs::Marker decision;
    decision.header=p.header;
    decision.ns="map_observation";
    decision.type=visualization_msgs::Marker::TEXT_VIEW_FACING;
    decision.action=visualization_msgs::Marker::ADD;
    decision.pose=p.pose;
    decision.pose.position.z+=.5;
    decision.scale.z=.25;
    decision.color.a=1;
    decision.color.r=corrections?0.f:1.f;
    decision.color.g=corrections?1.f:0.f;
    decision.text=m.arm=='K'?m.stats.k_update:(m.arm=='H'||m.arm=='R'||m.arm=='J')?m.stats.h_result:(corrections?"Map observation submitted":"No map observation");
    if(m.arm=='J')decision.text=m.stats.h_attempt+"  "+m.stats.h_result;
    valid.publish(decision);
    p.pose=poseMessage(post);
    poses.poses.push_back(p);
    if(poses.poses.size()%10==1){poses.header.stamp=p.header.stamp;path.publish(poses);}
    if(m.inspect_now||m.arm=='H'||m.arm=='J'){
      visualization_msgs::Marker marker;
      marker.header=p.header;marker.ns="m2";marker.type=visualization_msgs::Marker::ARROW;
      marker.action=m.stats.weak.norm()>0?visualization_msgs::Marker::ADD:visualization_msgs::Marker::DELETE;
      marker.pose.orientation.w=1;marker.scale.x=.05;marker.scale.y=.15;marker.scale.z=.2;
      marker.color.r=1;marker.color.g=.3;marker.color.a=1;
      auto a=p.pose.position, e=a;
      e.x+=3*m.stats.weak.x();e.y+=3*m.stats.weak.y();e.z+=3*m.stats.weak.z();
      marker.points={a,e};weak.publish(marker);
    }
    std_msgs::UInt64MultiArray io;
    io.data={stamp,++count,input,backlog,ros::WallTime::now().toNSec()};
    status.publish(io);
  }
};

class Engine {
 public:
  Engine(const std::string& pcd,const std::string& raster,const std::string& centroid,
         const std::string& anchor,const std::string& folder,std::string selection,
         size_t frames,int threads,ros::NodeHandle* node)
      : out(folder),arms(std::move(selection)),limit(frames),target(loadTarget(pcd)),map(loadBump(raster,centroid)) {
    std::filesystem::create_directories(out);
    if(const char* at=std::getenv("M4_LATE_FORK"))late_fork=std::stoull(at);
    diagnostic=std::getenv("M4_SURFACE_DIAG")!=nullptr;
    if(diagnostic){
      fixed.open(out+"/fixed_raw.csv");
      fixed<<std::setprecision(16)<<"frame,stamp_ns,seed,arm,selected,effective,initial_replacements,final_replacements,coarse_queries,fine_queries,coarse_pairs,fine_chart,fine_valid,iter,select_ms,match_ms,accepted,seed_x,seed_y,seed_z,x,y,z,rotation_rad\n";
      profiles.open(out+"/profile_raw.csv");
      profiles<<std::setprecision(16)<<"frame,stamp_ns,seed,shift_m,native,replaced_reward,coarse_native_cpp,coarse_support,fine_chart,fine_valid,replacements,fixed_score,axis_g,axis_psd,retained_raw_reward,selected_raw_reward,selected_fine_reward,author_gradient_cases,author_gradient_rms\n";
      trials.open(out+"/trials_raw.csv");
      trials<<std::setprecision(16)<<"frame,iter,attempt,actual_improvement,guarded_improvement,fixed_improvement,current_replaced,trial_replaced,common_replaced,accepted\n";
    }
    if(diagnostic || arms.find('V')!=std::string::npos) {
      vgicp=std::make_unique<fast_gicp::FastVGICP<Point,Point>>();
      vgicp->setNumThreads(threads);
      vgicp->setResolution(1.);
      vgicp->setInputTarget(target);
    }
    if(std::getenv("M4_QUERY_TRACE")){
      query_trace.open(out+"/query_profile.csv");
      query_trace<<"arm,frame,measured_queries,hit_or_leaf_terms,map_query_ms,backend\n";
    }
    if(arms.find('C')!=std::string::npos&&arms.find('D')==std::string::npos) arms="D"+arms;
    if(arms.find('D')!=std::string::npos){
      arms.erase(arms.find('D'),1);
      arms="D"+arms;
    }
    native.configure(target,1.,threads);
    if(diagnostic || arms.find('B')!=std::string::npos){
      coarse=std::make_unique<Native>();
      coarse->configure(target,2.,threads);
    }
    std::ifstream input(anchor);
    Stamp state_stamp=0,observation_stamp=0;
    V3 pos,vel,ba,bg,compensation,acc,gyro;
    float qx,qy,qz,qw;
    Stamp imu_stamp;
    size_t support;
    std::string line,last_row;
    while(std::getline(input,line)) if(!line.empty()) last_row=line;
    std::istringstream init(last_row);
    if (!(init >> state_stamp >> observation_stamp >> pos.x() >> pos.y() >> pos.z()
            >> qx >> qy >> qz >> qw >> vel.x() >> vel.y() >> vel.z()
            >> ba.x() >> ba.y() >> ba.z() >> bg.x() >> bg.y() >> bg.z()
            >> compensation.x() >> compensation.y() >> compensation.z() >> acc_scale >> imu_stamp
            >> acc.x() >> acc.y() >> acc.z() >> gyro.x() >> gyro.y() >> gyro.z() >> support)
        || state_stamp!=imu_stamp || state_stamp!=observation_stamp || state_stamp>=START
        || START-state_stamp>200000000ULL || support==0 || !std::isfinite(acc_scale) ||
        acc_scale<=0 || std::abs(compensation.norm()-9.80665f)>1e-4f)
      throw std::runtime_error("Missing or invalid strictly causal handoff state");
    const auto Q=Eigen::Quaternionf::FromTwoVectors(compensation.normalized(),V3::UnitZ());
    map_from_filter.topLeftCorner<3,3>()=Q.conjugate().toRotationMatrix();
    const Eigen::Quaternionf q=(Q*Eigen::Quaternionf(qw,qx,qy,qz)).normalized();
    anchor_time=state_stamp;
    previous=Imu{imu_stamp,acc*acc_scale,gyro};

    std::ifstream poses(std::filesystem::path(anchor).parent_path()/"author_motion.csv");
    std::deque<Motion> history;
    Stamp stamp;
    V3 historical_pos;
    while (poses>>stamp>>historical_pos.x()>>historical_pos.y()>>historical_pos.z()>>qx>>qy>>qz>>qw) {
      if (stamp>anchor_time || (!history.empty() && stamp<=history.back().t))
        throw std::runtime_error("Invalid handoff motion ordering");
      history.push_back({stamp,Q*historical_pos,(Q*Eigen::Quaternionf(qw,qx,qy,qz)).normalized()});
    }
    if (history.size()<2 || history.back().t!=anchor_time)
      throw std::runtime_error("Incomplete handoff motion history");

    auto* reg=new Matcher('F',target,map,native,nullptr,map_from_filter);
    Registration::Ptr holder(reg);
    auto tracker=std::make_unique<Tracker>(holder,Q*pos,q,0.);
    Eigen::VectorXf mean(16);
    mean<<Q*pos,Q*vel,q.w(),q.x(),q.y(),q.z(),ba,bg;
    tracker->importAuthorState(mean,rosTime(state_stamp),rosTime(observation_stamp));
    warm=std::make_unique<Branch>(holder,*reg,std::move(tracker),history,anchor_time,out+"/warm.csv");
    if(node){
      view=std::make_unique<View>(*node,*target);
      view->map_from_filter=map_from_filter;
      geometry_msgs::PoseStamped initial_pose;
      initial_pose.header.frame_id="map";
      initial_pose.header.stamp=rosTime(anchor_time);
      initial_pose.pose=poseMessage(map_from_filter*warm->tracker->matrix());
      view->initial.publish(initial_pose);
    }
  }
  void add(const sensor_msgs::Imu& msg){
    if(msg.header.stamp.toNSec()<=anchor_time) return;
    const Imu sample{msg.header.stamp.toNSec(),
      acc_scale*V3(msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z),
      V3(msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z)};
    if(!imu.empty()&&sample.t<=imu.back().t) throw std::runtime_error("IMU order");
    imu.push_back(sample);
    drain();
  }
  void add(const livox_ros_driver::CustomMsg& msg) {
    if(msg.header.stamp.toNSec()+200000000ULL<anchor_time||done()) return;
    Scan scan=convert(msg);
    if(scan.last<START || scan.returns.empty()) return;
    if(scan.first<warm->history.front().t) throw std::runtime_error("LiDAR before handoff motion history");
    if(scan.last<=last_enqueued) throw std::runtime_error("LiDAR order");
    last_enqueued=scan.last;
    waiting.push_back(std::move(scan));
    ++input_count;
    drain();
  }
  bool done()const {return limit&&frame>=limit;}
  void finish(){
    std::ofstream s(out+"/receipt.csv");
    s<<"test_outputs,lidar_received_after_anchor,pending,peak_pending,last_scan_ns\n"
      <<frame<<','<<input_count<<','<<waiting.size()<<','<<peak_pending<<','<<last_enqueued<<'\n';
  }
 private:
  std::string out,arms;
  size_t limit,frame=0,input_count=0,peak_pending=0;
  Stamp anchor_time,last_enqueued=0;
  float acc_scale=1;
  Pose map_from_filter=Pose::Identity();
  Cloud::Ptr target;
  std::shared_ptr<const bievr::BIEVRMap> map;
  Native native;
  std::unique_ptr<Native> coarse;
  std::unique_ptr<Branch> warm;
  std::vector<std::unique_ptr<Branch>> branches;
  std::deque<Imu> imu;
  std::deque<Scan> waiting;
  std::optional<Imu> previous;
  std::unique_ptr<View> view;
  std::ofstream query_trace,fixed,profiles,trials,recovery_events,recovery_candidates;
  size_t late_fork=0;
  bool diagnostic=false;
  std::unique_ptr<fast_gicp::FastVGICP<Point,Point>> vgicp;

  void addBranch(char arm,const Branch& from) {
    auto* matcher=new Matcher(arm,target,map,native,coarse.get(),map_from_filter,vgicp.get());
    Registration::Ptr ptr(matcher);
    matcher->h_m1=std::getenv("H_M1") && std::string(std::getenv("H_M1"))=="1";
    if(arm=='R'){
      recovery_events.open(out+"/recovery_events.csv");
      recovery_candidates.open(out+"/recovery_candidates.csv");
      recovery_events<<"frame,stamp_ns,trigger,outcome,past,slots,modes,single_ms,past_ms,refine_ms,guard_ms,total_ms\n";
      recovery_candidates<<"frame,stamp_ns,stage,slot,x,y,z,axis_x,axis_y,axis_z,support,single_loss,single_legal,temporal_loss,temporal_legal,past0_support,past0_loss,past1_support,past1_loss\n";
      matcher->candidate_log=&recovery_candidates;
      matcher->recovery_log=&recovery_events;
    }
    if(arm=='J')matcher->h_m1=true;
    auto estimator=from.tracker->r2_fork(ptr);
    if((estimator->logged_mean()-from.tracker->logged_mean()).norm()!=0 ||
       (estimator->covariance()-from.tracker->covariance()).norm()!=0)
      throw std::runtime_error("Fork changes common UKF state");
    branches.push_back(std::make_unique<Branch>(ptr,*matcher,std::move(estimator),from.history,from.predicted,out+"/"+arm+".csv"));
  }

  void fixedDiagnostics(const bievr::Pointcloud& high,const Pose& guess,Stamp t) {
    const V3 axis=V3(.975002f,.22058f,-.0267369f).normalized();
    const char* seed_id="F";
    for(char method:std::string("ABDFGPIV")){
      Matcher probe(method,target,map,native,coarse.get(),Pose::Identity(),vgicp.get());
      probe.high=high;
      probe.frame_number=frame;
      if(method=='G') probe.trials_output=&trials;
      const auto cloud=cloudOf(high);
      probe.setInputSource(cloud);
      Cloud aligned;
      probe.align(aligned,guess);
      const auto fit=probe.getFinalTransformation();
      const auto& s=probe.stats;
      const Eigen::Matrix3f difference=guess.topLeftCorner<3,3>().transpose()*fit.topLeftCorner<3,3>();
      fixed<<frame<<','<<t<<','<<seed_id<<','<<method<<','<<s.selected<<','<<s.effective<<','
           <<s.replaces_initial<<','<<s.replaces_final<<','<<s.g_queries<<','<<s.f_queries<<','
           <<s.coarse_pairs<<','<<s.fine_chart<<','<<s.fine_valid<<','<<s.iterations<<','
           <<s.select_ms<<','<<s.match_ms<<','<<probe.observations<<','
           <<guess(0,3)<<','<<guess(1,3)<<','<<guess(2,3)<<','
           <<fit(0,3)<<','<<fit(1,3)<<','<<fit(2,3)<<','<<Eigen::AngleAxisf(difference).angle()<<'\n';
    }
    const LocalPose initial(guess.cast<double>());
    bievr::Pointcloud coarse_points,fine_points;
    bievr::sampleInformed(*map,initial,high,coarse_points,fine_points,.1,300);
    auto chosen=fine_points+coarse_points;
    const auto objective=native.surfaceObjective(*map);
    std::vector<surface::PointTerms> associations;
    objective.evaluate(chosen,initial,true,&associations);
    std::ofstream region;
    if(frame==75 || frame==2548){
      region.open(out+"/support_"+std::to_string(frame)+".csv");
      region<<std::setprecision(12)<<"x,y,z,leaf_x,leaf_y,leaf_z,surface_x,surface_y,surface_z,coarse_leaves,replaced\n";
      for(size_t i=0;i<chosen.size();++i){
        const auto& point=associations[i];
        const Eigen::Vector3d x=initial*chosen[i];
        const auto none=Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
        Eigen::Vector3d center=none,detail=none;
        if(point.used) center=(point.leaf?point.leaf:point.neighbors[0])->getMean();
        surface::Fine h;
        if(point.patch && surface::height(*point.patch,map->inv_px_size,x,h)) detail=x-h.normal*h.residual;
        region<<x.x()<<','<<x.y()<<','<<x.z()<<','<<center.x()<<','<<center.y()<<','<<center.z()<<','
              <<detail.x()<<','<<detail.y()<<','<<detail.z()<<','<<int(point.used)<<','<<(point.leaf!=nullptr)<<'\n';
      }
    }
    surface::V6 v=surface::V6::Zero();
    v.head<3>()=initial.linear().transpose()*axis.cast<double>();
    for(double delta:{-1.0,-.50,-.20,-.05,0.,.05,.20,.50,1.0}){
      LocalPose pose=initial;
      pose.translation()+=delta*axis.cast<double>();
      std::vector<surface::PointTerms> terms;
      const auto e=objective.evaluate(chosen,pose,true,&terms,true);
      double changed_raw=0.,changed_fine=0.,squared_derivative_delta=0.;
      size_t derivative_count=0;
      for(size_t i=0;i<terms.size();++i){
        const auto& term=terms[i];
        if(!term.patch) continue;
        changed_raw+=term.selected_raw;
        changed_fine+=term.selected_raw+term.delta;
        const Eigen::Vector3d x=pose*chosen[i],local=term.patch->T_C_W_*x;
        const auto inv=map->inv_px_size;
        double value,du,dv;
        surface::Fine h;
        if(!bievr::sampleValueAndGradient(term.patch,local.x()*inv,local.y()*inv,value,du,dv) ||
           !surface::height(*term.patch,inv,x,h)) continue;
        const Eigen::Vector3d author=term.patch->T_C_W_.linear().transpose()*Eigen::Vector3d(-inv*du,-inv*dv,1.);
        squared_derivative_delta+=(author-h.gradient).squaredNorm();
        ++derivative_count;
      }
      const double raw=native.scoreAt(cloudOf(chosen),pose.matrix().cast<float>());
      profiles<<frame<<','<<t<<','<<seed_id<<','<<delta<<','<<e.native<<','<<e.reward<<','<<raw<<','
              <<e.direct<<','<<e.chart<<','<<e.valid<<','<<e.replaced<<','
              <<objective.fixedTrial(chosen,pose,associations)<<','<<v.dot(e.grad)<<','<<v.dot(e.psd*v)<<','
              <<e.native-changed_raw<<','<<changed_raw<<','<<changed_fine<<','<<derivative_count<<','
              <<(derivative_count?std::sqrt(squared_derivative_delta/derivative_count):0.)<<'\n';
    }
  }

  void fork() {
    std::ofstream s(out+"/common_state.txt");
    s<<std::setprecision(12)<<"last_imu_stamp_ns_or_held_scan_tail "<<warm->predicted
      <<"\nlast_warm_correction_ns "<<warm->tracker->last_correction_time().toNSec()
      <<"\nmean_p_v_qwxyz_accbias_gyrobias "<<warm->tracker->logged_mean().transpose()
      <<"\ncovariance\n"<<warm->tracker->covariance()<<"\ngravity_world 0 0 -9.80665\n";
    if(late_fork) addBranch('F',*warm);
    else for(char a:arms) addBranch(a,*warm);
  }

  void drain() {
    peak_pending=std::max(peak_pending,waiting.size());
    while(!waiting.empty()&&!imu.empty()&&imu.back().t>=waiting.front().last&&!done()){
      Scan scan=std::move(waiting.front());waiting.pop_front();
      std::vector<Imu> observations;
      while(!imu.empty()&&imu.front().t<=scan.last) {
        observations.push_back(imu.front());
        previous=imu.front();
        imu.pop_front();
      }
      if(!previous) continue;
      if(previous->t<scan.last){
        const auto& upper=imu.front();
        const float alpha=double(scan.last-previous->t)/double(upper.t-previous->t);
        auto exact=*previous;
        exact.t=scan.last;
        exact.acc+=alpha*(upper.acc-exact.acc);
        exact.gyro+=alpha*(upper.gyro-exact.gyro);
        observations.push_back(exact);
        previous=exact;
      }
      if(scan.last<START){
        update(*warm,scan,observations,0,false);
        continue;
      }
      if(branches.empty()) fork();
      if(late_fork && frame==late_fork) {
        const Branch& reference=*branches.front();
        for(char a:arms) if(a!='F') addBranch(a,reference);
      }
      size_t d_budget=0;
      for(auto& branch:branches){
        update(*branch,scan,observations,d_budget,true);
        if(branch->matcher.arm=='D')d_budget=branch->matcher.stats.selected;
      }
      ++frame;
    }
  }

  void update(Branch& branch,const Scan& scan,const std::vector<Imu>& observations,size_t budget,bool testing) {
    const auto begin=Clock::now();
    for(const auto& sample:observations)branch.predict(sample);
    const Pose predicted_pose=map_from_filter*branch.tracker->matrix();
    const V3 pred=predicted_pose.topRightCorner<3,1>();
    const V3 pred_vel=map_from_filter.topLeftCorner<3,3>()*branch.tracker->vel();
    const double predict_ms=elapsedMs(begin);
    auto& matcher=branch.matcher;
    const auto deskew_start=Clock::now();
    bievr::voxelDownsample(branch.deskew(scan),matcher.high,.1);
    const double deskew_ms=elapsedMs(deskew_start);
    if(!matcher.high.size()) throw std::runtime_error("Empty scan");
    matcher.peer_budget=budget;
    matcher.inspect_now=testing&&(frame%25==0)&&matcher.arm!='H'&&matcher.arm!='K'&&matcher.arm!='R'&&matcher.arm!='J';
    matcher.frame_number=frame;
    matcher.query_trace=query_trace.is_open()?&query_trace:nullptr;
    const auto corr_start=Clock::now();
    const auto before_mean=branch.tracker->logged_mean();
    const auto before=branch.tracker->map_updates;
    branch.tracker->decision_hook=[&](const Pose& prediction,Pose& matched){
      return mapAdmission(*branch.tracker,matcher,prediction,matched);
    };
    if(matcher.arm=='H'||matcher.arm=='K'||matcher.arm=='R'||matcher.arm=='J') matcher.h_pred_cov=branch.tracker->covariance();
    if(matcher.arm=='R'){
      matcher.scan_stamp=scan.last;
      matcher.recovery_velocity=pred_vel;
      matcher.past=branch.recovery_history.propagate(observations,scan.last);
    }
    branch.tracker->correct(rosTime(scan.last),cloudOf(matcher.high));
    if(!branch.history.empty()){
      branch.history.back().p=branch.tracker->pos();
      branch.history.back().q=branch.tracker->quat().normalized();
    }
    const size_t count=branch.tracker->map_updates-before;
    if(count>1) throw std::runtime_error("Repeated map observation");
    if(matcher.arm=='R'){
      if(matcher.stats.h_attempt!="F")branch.recovery_history.anchors.clear();
      else if(count)branch.recovery_history.keep(std::move(matcher.recovery_points),*branch.tracker,branch.registration,scan.last);
    }
    const double core=elapsedMs(begin);
    const double corr=elapsedMs(corr_start)-matcher.stats.select_ms-matcher.stats.match_ms-matcher.stats.probe_ms;
    const auto s=matcher.stats;
    const Pose posterior=map_from_filter*branch.tracker->matrix();
    const V3 post=posterior.topRightCorner<3,1>();
    const Eigen::Quaternionf q(posterior.topLeftCorner<3,3>());
    const Pose registered=map_from_filter*matcher.getFinalTransformation();
    const V3 vel=map_from_filter.topLeftCorner<3,3>()*branch.tracker->vel();
    const auto mean=branch.tracker->logged_mean();
    const double lag=view? (ros::Time::now()-rosTime(scan.last)).toSec()*1000. : 0.;
    double publish_ms=0.;
    if(view&&testing&&branch.matcher.arm==arms.back()){
      const auto publish_start=Clock::now();
      view->publish(branch,scan.last,waiting.size(),input_count,predicted_pose,count);
      publish_ms=elapsedMs(publish_start);
    }
    branch.stream<<frame<<','<<scan.last<<','<<post.x()<<','<<post.y()<<','<<post.z()<<','
      <<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<registered(0,3)<<','<<registered(1,3)<<','<<registered(2,3)<<','<<count<<','
      <<s.input<<','<<s.selected<<','<<s.effective<<','<<s.coarse<<','<<s.fine<<','<<s.iterations<<','<<s.coarse_iterations<<','
      <<s.step<<','<<s.converged<<','<<s.probability<<','<<scan.convert_ms<<','<<predict_ms<<','<<deskew_ms<<','<<s.select_ms<<','
      <<s.match_ms<<','<<s.probe_ms<<','<<corr<<','<<core<<','<<elapsedMs(begin)+scan.convert_ms<<','<<lag<<','
      <<s.leaves_initial<<','<<s.leaves_final<<','<<s.changes<<','<<s.hits<<','<<s.gradient0<<','<<s.gradient1<<','
      <<s.m2<<','<<s.weak_dim<<','<<s.weak.x()<<','<<s.weak.y()<<','<<s.weak.z()<<','
      <<pred.x()<<','<<pred.y()<<','<<pred.z()<<','<<pred_vel.x()<<','<<pred_vel.y()<<','<<pred_vel.z()<<','
      <<vel.x()<<','<<vel.y()<<','<<vel.z()<<','<<mean(10)<<','<<mean(11)<<','<<mean(12)<<','
      <<mean(13)<<','<<mean(14)<<','<<mean(15)<<','
      <<s.replaces_initial<<','<<s.replaces_final<<','<<s.g_queries<<','<<s.f_queries<<','
      <<s.trials<<','<<s.rejected_support<<','<<s.fine_chart<<','<<s.fine_valid<<','<<s.coarse_pairs<<','
      <<s.score_native<<','<<s.score_g<<','<<s.h_attempt<<','<<s.h_result<<','<<s.h_reason<<','<<s.h_end_m2<<','
      <<s.h_screen_ms<<','<<s.h_validate_ms<<','<<s.h_innovation<<','<<s.h_nis<<','<<s.h_seed_hits<<','<<s.h_end_hits<<','
      <<s.h_effective_fraction<<','<<s.h_m1_selected<<','
      <<s.k_space.rank<<','<<s.k_space.support<<','<<s.k_space.split_noise;
    for(int j=0;j<6;++j)branch.stream<<','<<s.k_space.eigen(j);
    const Eigen::VectorXf change=mean-before_mean;
    const auto U=s.k_space.basis.leftCols(s.k_space.rank);
    const auto weak=motion::Mat6::Identity()-U*U.transpose();
    branch.stream<<','<<s.k_update<<','<<s.k_info_ms<<','<<s.k_project_ms<<','<<s.k_retained<<','<<s.k_removed
      <<','<<change.head<3>().norm()<<','<<change.segment<3>(3).norm()<<','<<change.segment<3>(10).norm()
      <<','<<change.segment<3>(13).norm()<<','<<weak(0,0)<<','<<weak(1,1)<<','<<weak(2,2)
      <<','<<s.k_f_would_update<<','<<s.k_shadow_dp<<','<<s.k_shadow_dv<<','<<s.k_shadow_dba<<','<<s.k_shadow_dbg<<','<<s.ordered_matches<<','<<s.frontend_pack_ms<<','<<s.m2_initial_ms<<','
      <<s.m2_terminal_ms<<','<<publish_ms<<'\n';
    if(diagnostic && branch.matcher.arm=='F'){
      static const std::set<size_t> frames{30,50,70,75,80,120,2524,2548,2557,2580,2605,2615};
      if(frames.count(frame)) fixedDiagnostics(matcher.high,predicted_pose,scan.last);
    }
    if(view)branch.stream.flush();
  }
};

#include "normal_runner.hpp"

int main(int argc,char** argv) {
  try {
    if(argc==6 && std::string(argv[1])=="iilabs"){
      ros::Time::init();
      tbb::global_control cap(tbb::global_control::max_allowed_parallelism,8);
      auto target=normal_regression::loadPc(argv[2],3);
      Native native;
      native.configure(target,1.,8);
      const std::filesystem::path out=argv[5];
      std::filesystem::create_directories(out);
      std::ofstream receipt(out/"map_receipt.csv");
      auto map=normal_regression::prepare(argv[3],receipt);
      for(const std::string area:{"east","west","turn"}){
        normal_regression::window(std::filesystem::path(argv[4])/area/"full",out/(area+".csv"),target,map,native);
      }
      return 0;
    }
    if(argc==4&&std::string(argv[1])=="centroids"){centroids(argv[2],argv[3]);return 0;}
    const bool live=argc>1&&std::string(argv[1])=="live";
    ros::Time::init();
    std::unique_ptr<ros::NodeHandle> node;
    if(live){ros::init(argc,argv,"m4_shield1");node=std::make_unique<ros::NodeHandle>();}
    if(argc!=10) throw std::runtime_error("BAG|live NDT BUMP CENTROIDS ANCHOR OUTPUT ARMS LIMIT THREADS");
    const int threads=std::stoi(argv[9]);
    tbb::global_control cap(tbb::global_control::max_allowed_parallelism,threads);
    Engine engine(argv[2],argv[3],argv[4],argv[5],argv[6],argv[7],std::stoul(argv[8]),threads,node.get());
    ros::Subscriber laser,imu;
    if(live){
      laser=node->subscribe<livox_ros_driver::CustomMsg>("/livox/lidar",512,[&](const livox_ros_driver::CustomMsg::ConstPtr& p){engine.add(*p);});
      imu=node->subscribe<sensor_msgs::Imu>("/livox/imu",8192,[&](const sensor_msgs::Imu::ConstPtr& p){engine.add(*p);});
      ros::spin();
    }else{
      rosbag::Bag bag;
      bag.open(argv[1],rosbag::bagmode::Read);
      rosbag::View view(bag,rosbag::TopicQuery(std::vector<std::string>{"/livox/lidar","/livox/imu"}),rosTime(1706671529000000000ULL));
      for(const auto& msg:view){
        if(engine.done())break;
        if(auto p=msg.instantiate<sensor_msgs::Imu>())engine.add(*p);
        else if(auto p=msg.instantiate<livox_ros_driver::CustomMsg>())engine.add(*p);
      }
    }
    engine.finish();
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
