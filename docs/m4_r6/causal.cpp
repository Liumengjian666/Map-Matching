#include "recovery.hpp"
#include "gicp_interface.hpp"

static long t11_rss_kib() {
  std::ifstream proc("/proc/self/status");
  std::string line;
  while(std::getline(proc,line))
    if(line.rfind("VmRSS:",0)==0)return std::stol(line.substr(6));
  return -1;
}

#include "input_receipt.hpp"
#include <hdl_localization/pose_estimator.hpp>
#include <functional>
#include <set>
#include <cstdlib>
#include <numeric>
#include <deque>
#include <thread>
#include <pcl/kdtree/kdtree_flann.h>

#define main archived_q2_search_main
#include "search_reuse.hpp"
#undef main

struct Candidate {
  Pose start, end;
  bool boundary;
  Score score;
  int iterations;
};

struct Diagnostic {
  Eigen::Matrix<double,6,6> h = Eigen::Matrix<double,6,6>::Zero();
  Eigen::Matrix<double,6,1> eigen = Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,6> basis = Eigen::Matrix<double,6,6>::Identity();
};

Diagnostic local_information(InstrumentedScorer& ndt,const Cloud& source,const Pose& pose,
                             const std::vector<q1::PointScore>& details) {
  Diagnostic d;
  for (std::size_t i=0;i<source.size();++i) {
    const auto& cells=details[i].neighborhoods;
    if (cells.empty()) continue;
    const auto p=source[i].getVector3fMap().cast<double>().eval();
    Eigen::Matrix3d skew;
    skew<<0,-p.z(),p.y(),p.z(),0,-p.x(),-p.y(),p.x(),0;
    const Eigen::Matrix3d r=pose.topLeftCorner<3,3>().cast<double>();
    Eigen::Matrix<double,3,6> j;
    j<<r,-r*skew/5.;
    Eigen::Matrix3d w=Eigen::Matrix3d::Zero();
    for (const auto& term:cells) w+=term.score*ndt.cells().at(term.cell).getInverseCov();
    d.h.noalias()+=j.transpose()*w*j;
  }
  Eigen::SelfAdjointEigenSolver<Mat6> es(d.h);
  if(es.info()!=Eigen::Success) throw std::runtime_error("information eigen decomposition failed");
  d.eigen=es.eigenvalues();d.basis=es.eigenvectors();
  return d;
}

#include "subspace.hpp"
#include "socket_client.hpp"

template<typename M>
void list(std::ostream& out,const Eigen::MatrixBase<M>& a) {
  for (Eigen::Index r=0;r<a.rows();++r) for(Eigen::Index c=0;c<a.cols();++c) {
    if(r||c)out<<';';
    out<<a(r,c);
  }
}
void pose_csv(std::ostream& out,const Pose& p) {
  for(int i=0;i<4;++i)for(int j=0;j<4;++j)out<<','<<p(i,j);
}

std::string quote(const fs::path& path) {
  std::string s="'";
  for(char c:path.string())s+=(c=='\'' ? "'\\''" : std::string(1,c));
  return s+"'";
}

struct Geometry {
  std::vector<int> ids;
  int blocks=0,common=0,unknown=0,supported=0,fine_candidate=-1, fine_inliers=0;
  float axial=0;
  Eigen::Vector3f axis=Eigen::Vector3f::Zero();
  std::string status="NOT_RUN";
};

Geometry geometry(const fs::path& out,const fs::path& helper,const fs::path& map,const Cloud& source,
                  const std::vector<Candidate>& candidates,double available,
                  const std::string& policy,const Cloud& fine) {
  Geometry result;
  if(available<=0){result.status="DEADLINE";return result;}
  fs::create_directory(out);
  pcl::io::savePCDFileBinary((out/"source.pcd").string(),source);
  if(policy!="E1")pcl::io::savePCDFileBinary((out/"fine_source.pcd").string(),fine);
  {
    std::ofstream file(out/"poses.tsv");
    file<<std::setprecision(10);
    for(const auto& c:candidates) {
      for(int i=0;i<4;++i)for(int j=0;j<4;++j)file<<c.end(i,j)<<' ';
      file<<'\n';
    }
  }
  const double limit=std::min(policy=="E1"?4.:8.,available);
  const std::string command="OPENBLAS_NUM_THREADS=1 timeout "+std::to_string(limit)+
    " /usr/bin/python3 "+quote(helper)+" "+quote(out)+" "+quote(map)+" "+policy+" > "+quote(out/"geometry.log")+" 2>&1";
  if(std::system(command.c_str())!=0) {result.status="MODEL_OR_TIMEOUT";return result;}
  std::ifstream choice(out/"fine_result.tsv");
  if(choice && !(choice>>result.fine_candidate>>result.axial>>result.axis.x()>>result.axis.y()>>result.axis.z()>>result.fine_inliers))result.fine_candidate=-1;
  std::ifstream in(out/"mask.tsv");
  in>>result.status>>result.common>>result.unknown>>result.blocks>>result.supported;
  int i;
  while(in>>i){
    need(i>=0 && static_cast<std::size_t>(i)<source.size(),"geometry returned invalid point id");
    result.ids.push_back(i);
  }
  need(std::is_sorted(result.ids.begin(),result.ids.end()) &&
       std::adjacent_find(result.ids.begin(),result.ids.end())==result.ids.end(),"duplicate geometry point id");
  return result;
}

int refine_frozen(int argc,char** argv) {
  need(argc==7,"refine SOURCE MAP SEED_TSV POOL_TSV OUTPUT_TSV");
  const auto cloud=downsample(load(argv[2]));
  InstrumentedScorer scorer(downsample(load(argv[3])));
  auto read_pose=[](std::istream& stream,Pose& t){
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)if(!(stream>>t(i,j)))return false;
    return t.allFinite();
  };
  std::ifstream seed_file(argv[4]),pool_file(argv[5]);Pose seed,mode,candidate;
  need(read_pose(seed_file,seed)&&read_pose(seed_file,mode),"invalid seed pose");
  std::vector<Pose> pool;
  while(read_pose(pool_file,candidate))pool.push_back(candidate);
  scorer.setInputSource(cloud);
  const auto start=Clock::now();
  Cloud moved_cloud;
  scorer.align(moved_cloud,seed);
  const auto end=scorer.getFinalTransformation();
  const bool numeric=end.allFinite();
  const auto score_before=scorer.fixed(*cloud,seed);
  const auto score_after=numeric?scorer.fixed(*cloud,end):Score{};
  const auto moved=numeric?distance(end,seed):std::numeric_limits<double>::infinity();
  const auto angled=numeric?angle(end,seed):std::numeric_limits<double>::infinity();
  bool escape=moved>.25||angled>2;
  for(const auto& other:pool)if(!close(other,mode)&&numeric&&close(end,other))escape=true;
  const bool valid=numeric&&scorer.hasConverged()&&scorer.getFinalNumIteration()>0&&
    score_after.associated*2>=cloud->size();
  const Pose checked=valid&&!escape?end:seed;
  auto out=file(argv[6],"converged,iterations,moved_m,moved_deg,mode_escape,accepted_r2,before_reward,after_reward,seconds,r0,r1,r2");
  out<<scorer.hasConverged()<<','<<scorer.getFinalNumIteration()<<','<<moved<<','<<angled<<','<<escape<<','
     <<(valid&&!escape)<<','<<score_before.native<<','<<score_after.native<<','<<elapsed(start)<<',';
  list(out,seed);out<<',';list(out,end);out<<',';list(out,checked);out<<'\n';
  return 0;
}

#ifndef P64_DIRECTIONAL_TOOL

#include "selection.hpp"
#include "fixed.hpp"
#include "evaluation_hooks.hpp"


struct Scale: m1::Matcher {
 float h;
 Scale(Cloud::ConstPtr target,float r,int limit):m1::Matcher(target),h(r){
    if(r!=1){setResolution(r);setInputTarget(target);}
    setMaximumIterations(limit);setNumThreads(8);
 }
 void receipt(std::ostream& f,double ms){
   size_t good=0,pts=0;
   for(auto& k:cells())if(k.second.getPointCount()>=6){
     ++good;pts+=k.second.getPointCount();
   }
   f<<h<<','<<cells().size()<<','<<good<<','<<pts<<','<<ms<<','<<t11_rss_kib()<<std::endl;
 }
 int support(const Cloud& c,const Pose& t,bool probe=false){
    int hits=0;
    std::vector<TargetGridLeafConstPtr> nn;
    size_t n=probe?std::min<size_t>(1024,c.size()):c.size();
    for(size_t i=0;i<n;i++){
       Point p=c[i*c.size()/n];
       p.getVector3fMap()=(t*p.getVector4fMap()).head<3>().eval();
       target_cells_.getNeighborhoodAtPoint7(p,nn);
       for(auto l:nn)if(l->getPointCount()>=6 && (l->getMean()-p.getVector3fMap().cast<double>()).squaredNorm()<=(probe?.0625:3*h*h)){hits++;break;}
    }
    return hits;
 }
 bool valid(const Pose& t,int n){
   return n>=250 && hasConverged() && t.allFinite() && fabs(t.block<3,3>(0,0).determinant()-1)<.001;
 }
};
int main(int argc,char** argv) {
  try {
    if(argc==3&&std::string(argv[1])=="m8-calibrate")return m8::calibrate(argv[2]);
    if(argc==4&&std::string(argv[1])=="m8-init")return m8::bootstrap(argv[2],argv[3]);
    if(argc==6&&std::string(argv[1])=="m8-fixed")return m8::fixed(argv[2],argv[3],argv[4],std::stof(argv[5]));
    if(argc==4 && std::string(argv[1])=="m1-fixed") return m1::fixedExperiment(argv[2],argv[3]);
    if(argc>1&&std::string(argv[1])=="refine")return refine_frozen(argc,argv);
    if(argc!=9) throw std::runtime_error("v1 INPUT MAP NEW_OUTPUT MODE FORCE_INDEX DEADLINE_S STYLE GEOMETRY_SCRIPT");
    const fs::path dir=argv[1],map=fs::absolute(argv[2]),out=fs::absolute(argv[3]),helper=fs::absolute(argv[8]);
    const std::string mode=argv[4],style=argv[7];
    const int force=std::stoi(argv[5]); const double limit=std::stod(argv[6]);
    need(mode=="A"||mode=="OFF"||mode=="B"||mode=="C"||mode=="SHADOW"||mode=="ACTIVE"||mode=="FIXED"||mode=="E2_SHADOW"||mode=="E2_ACTIVE"||mode=="E3_SHADOW"||mode=="LOCAL_SHADOW"||mode=="Q10B_ICP_CONTROL"||mode=="R2_NATIVE"||mode=="R2_FINE"||mode.rfind("R4_",0)==0||mode.rfind("T3_",0)==0||mode.rfind("T4_",0)==0||mode.rfind("T5_",0)==0,"bad mode");
    const bool local_only=mode=="LOCAL_SHADOW";
    const bool fine_enabled=local_only||mode.find("E2_")==0||mode.find("E3_")==0;
    const std::string geometry_policy=local_only?"E2":fine_enabled?mode.substr(0,2):"E1";
    const bool active=mode=="ACTIVE"||mode=="E2_ACTIVE";
    std::deque<std::pair<Cloud::Ptr,Pose>> history;
    need(style=="S0"||style=="S3","bad search");
    need(fs::create_directory(out),"output already exists");
    const auto anchor_sec = t10::option("T13_FORK_SECONDS", "-1");
    const auto fork_mode = t10::option("T13_FORK_MODE", "NONE");
    const double fork_seconds = std::stod(anchor_sec);
    const bool protect = t10::option("T13_POLICY","A")=="P";
    auto protection_log=file(out/"protection.csv","frame,stamp_ns,noise_inflation_m2,axis_x,axis_y,axis_z,predicted_axis_step");

    std::uint64_t first_scan = 0;
    if(t10::option("T13_TRACE","0")=="1"){
      t13::trace.open(out/"gain.csv");
      t13::trace << std::setprecision(17) << "frame,gain,innovation,innovation_cov\n";
    }
    std::ifstream anchor(dir/"anchor.tsv"),scans(dir/"scans.tsv"),imu(dir/"imu.tsv");
    Eigen::Vector3f seed;float yaw;
    need(bool(anchor>>seed.x()>>seed.y()>>seed.z()>>yaw)&&scans&&imu,"missing sensor/anchor");
    Eigen::Quaternionf orientation(Eigen::AngleAxisf(yaw/deg,Eigen::Vector3f::UnitZ()));
    float qx,qy,qz,qw;
    if(anchor>>qx>>qy>>qz>>qw) orientation=Eigen::Quaternionf(qw,qx,qy,qz).normalized();
    auto memory_log=file(out/"t11_index_memory.csv","stage,rss_kib");
    memory_log<<"before_map,"<<t11_rss_kib()<<'\n';
    auto load_begin=Clock::now(); auto target=load(map);
    memory_log<<"after_map_load,"<<t11_rss_kib()<<'\n';
    record_cloud("TARGET",0,*target);
    const bool gicp_baseline=mode=="T5_I";
    const auto m1_method=t10::option("M1_METHOD","OFF");
    const double m1_fraction=std::stod(t10::option("M1_FRACTION","0.5"));
    const unsigned m1_seed=std::stoul(t10::option("M1_SEED","7"));
    need(m1_method=="OFF" || (mode=="T5_A" &&
         (m1_method=="M1" || m1_method=="VOXEL_ONCE" || m1_method=="RMS" || m1_method=="RANDOM")),
         "M1 requires frozen native mode");
    need(m1_fraction>0 && m1_fraction<=1,"invalid M1 fraction");
    
    auto arm6=t10::option("SCALE_ARM","A");
    bool cascade=arm6=="C"||arm6=="D";
    auto receipt6=file(out/"map6.csv","resolution,occupied,legal,points_in_legal,build_ms,rss_kib");
    memory_log<<"pcd_ms,"<<elapsed(load_begin)*1000<<std::endl;
    auto begin6=Clock::now();
    auto* ndt=new Scale(target,arm6=="B"?.5:1,cascade?25:35);
    ndt->receipt(receipt6,elapsed(begin6)*1000);
    begin6=Clock::now();
    std::unique_ptr<Scale> second(cascade?new Scale(target,.5,25):nullptr);
    if(second)second->receipt(receipt6,elapsed(begin6)*1000);
    auto detail6=file(out/"layers.csv","frame,stamp_ns,input,n1,n05,i1,i05,coarse_valid,fine_valid,delta_m,probe1,probe05,decision,updates,correct_ms");

    std::ofstream m1_log;
    if(ndt)ndt->setNumThreads(8);
    const float rms_lambda=std::stof(t10::option("M8_RMS_LAMBDA","0.004"));
    auto m8_timing=file(out/"sampling_timing.csv","frame,stamp_ns,available,actual_ndt_input,selection_ms,query_ms,ndt_ms,correct_ms,converged,iterations,fallback");
    if(m1_method!="OFF") {
      m1_log.open(out/"selection.csv");
      m1_log<<"frame,stamp_ns,available,actual_ndt_input,selection_ms,query_ms,queries,worst,weak,fallback,map_updates,ndt_ms\n";
    }
    pcl::Registration<Point,Point>::Ptr registration=
      gicp_baseline?make_gicp(target):pcl::Registration<Point,Point>::Ptr(ndt);
    t10::native.solver=ndt;
    memory_log<<"after_primary_index,"<<t11_rss_kib()<<'\n';
    hdl_localization::PoseEstimator tracker(registration,seed,
       orientation,0.0);
    InstrumentedScorer searcher(target);
    const bool t5_mode=mode.rfind("T5_",0)==0;
    const bool t4_mode=mode.rfind("T4_",0)==0;
    const char t5_arm=t5_mode?mode.back():'A';
    const bool t3_mode=mode.rfind("T3_",0)==0||t4_mode||(t5_mode&&t5_arm!='A'&&t5_arm!='I');
    auto t4_log=file(out/"t4_events.csv","frame,stamp_ns,trigger,admitted,ratio,hits,retained,local_pass,guard,switched,submitted_switch,candidates,modes,local_before,local_after,retention,guard_m,guard_deg,guard_cost,detect_s,selection_s,profile_s,bank_s,compare_s,fine_s,guard_s,queries,coarse_pose,submitted_pose");
    auto t4_bank=file(out/"t4_candidates.csv","frame,index,u_m,cost,kkt,pose");
    auto t4_compare=file(out/"t4_comparison.csv","frame,index,common,detail,blocks,diff_blocks,all_delta,fine_delta,reliable_delta,reliable_base");
    auto t4_filter_time=file(out/"t4_filter_tail.csv","frame,backend_tail_s");
    double t4_last_time=0.,t4_speed=0.;
    t3::Pose t4_previous=t3::Pose::Identity();
    std::unique_ptr<t3::FineMap> t3_map;
    std::unique_ptr<t3::Native> t3_native;
    if(t3_mode) {
      const char* path=std::getenv("T3_FINE_TILE");
      need(path!=nullptr,"T3_FINE_TILE required");
      t3_map.reset(new t3::FineMap(path));
      t3_native.reset(new t3::Native(target));
    }
    memory_log<<"after_active_indexes,"<<t11_rss_kib()<<'\n';
    auto stage_log=file(out/"t11_paths.csv","frame,stamp_ns,load_ms,voxel_ms,rss_kib");
    auto phase_log=file(out/"t11_policy.csv",
      "frame,stamp_ns,risk_state,reason,axis_x,axis_y,axis_z,trigger,admitted,switch,path");
    const char* delta_setting=std::getenv("T5_DELTA");
    const double t5_delta=delta_setting?std::stod(delta_setting):0.;
    const char* type_setting=std::getenv("T5_INJECTION");
    const std::string type=type_setting?type_setting:"STATE";
    const char* warm_setting=std::getenv("T5_WARMUP");
    const int warm=warm_setting?std::stoi(warm_setting):0;
    std::unique_ptr<t5::SurfaceIndex> t5_surface;
    if(t5_mode&&(t5_arm=='E'||t5_arm=='F'))
      t5_surface.reset(new t5::SurfaceIndex(std::getenv("T3_FINE_TILE")));
    auto t5_log=file(out/"t5_events.csv","frame,stamp_ns,arm,trigger,accepted,switched,submitted_switch,status,final_check,weak_ratio,geometry_hits,coarse_points,slots,modes,sigma_m,radius_m,extended,outward,det_s,coarse_s,bank_s,geom_s,fine_s,guard_s,strong_m,rotation_deg,strong_cost,fine_retention,submitted_pose");
    auto t5_bank=file(out/"t5_bank.csv","frame,kind,index,u_m,native_cost,kkt,pose");
    auto t5_pairs=file(out/"t5_pairs.csv","frame,left,right,common,selected,blocks,physical_bins,positive_margin,loss_left,loss_right,without_best,max_share,decisive");
    auto direction_log=file(out/"directional.csv","frame,stamp_ns,arm,action,ratio,hits,weak_innovation_m,axis_x,axis_y,axis_z,det_s");
    auto t8_log=file(out/"t8_profile.csv","frame,stage,metric,value,unit");
    auto t5_seed=file(out/"t5_injection.csv","frame,stamp_ns,kind,shift_m,mean_before,covariance_before");
    auto t3_log=file(out/"t3_events.csv","frame,stamp_ns,arm,trigger,admitted,ratio,hits,retained,coarse_steps,fine_hits,selection_s,coarse_s,fine_s,weak_shift,strong_shift,same_u_cost_delta,coarse_pose,fine_pose");
    auto poses=file(out/"trajectory.csv","frame,stamp_ns,latest_imu_ns,imu_count,iterations,converged,probability,source,supported,updates,last_update_ns,native_reward,normal_s,total_s"+
                      std::string(",")+[](){std::string s;for(auto k:{"pred","ndt","state"})for(int i=0;i<4;++i)for(int j=0;j<4;++j)s+=std::string(s.empty()?"":",")+k+std::to_string(i)+std::to_string(j);return s;}());
    auto diagnostics=file(out/"diagnostics.csv","frame,stamp_ns,weak,local_weak_rank,risk,spectrum,weak_subspace,proxy_matrix,native_hessian,covariance_before,covariance_after");
    auto actions=file(out/"decisions.csv","frame,stamp_ns,trigger,decision,actual,geometry_state,difference_support,common,unknown,blocks,co_support,score_calls,candidate_fits,refinement,search_s,view_s,refine_s,decision_s");
    auto candidates=file(out/"candidates.csv","frame,stamp_ns,candidate,source,boundary,iterations,support,full_native,max_native,mean_native,park,shared_native,n_points,half0,half1"+std::string(",start_matrix,end_matrix"));
    auto ranking=file(out/"rank_comparison.csv","frame,stamp_ns,full_native_best,geometry_best,differences");
    auto refining=file(out/"refinements.csv","frame,stamp_ns,selected,reported_converged,iterations,moved_m,moved_deg,mode_escape,prior_reward,after_reward,reference_free_R0,reference_free_R1,reference_free_R2");
    auto peak_meta=file(out/"peaks.csv","sample_id,method,metric,policy,index,ranking,retained,boundary,mode,reason,relative");
    auto r2=file(out/"r2_events.csv","frame,trigger,calls,slots,modes,winner,actual,elapsed_s,pose");
    auto interventions=file(out/"interventions.csv","frame,stamp_ns,native_angle_deg,result,support,steps,wall_s");
    const bool prediction_timing=std::getenv("T4_VISUALIZE")!=nullptr;
    auto prediction_log=file(out/"t10_prediction_timing.csv",
      "frame,maximum_predict_wall_gap_ms,maximum_predict_sensor_gap_ms,imu_samples");
    Clock::time_point previous_predict_wall{};
    auto states=file(out/"states.csv","frame,stamp_ns,last_scan_ns,first_imu_ns,last_imu_ns,prev,pred,post");
    std::uint64_t ns=0,imu_ns=0,last_imu=0,last_scan=0;
    Eigen::Vector3f acc,gyro;
    auto read_imu=[&](){return bool(imu>>imu_ns>>acc.x()>>acc.y()>>acc.z()>>gyro.x()>>gyro.y()>>gyro.z());};
    bool has_imu=read_imu();int frame=0,searches=0;
    const int expected_scans = std::stoi(t10::option("M8_FULL_SCAN_COUNT","0"));
    need(expected_scans>=0,"invalid expected scan count");
    const auto max_frames = expected_scans ? expected_scans : 1200;
    const int wait_seconds = std::stoi(t10::option("M8_INPUT_WAIT_S","0"));
    auto wait_log=file(out/"asset_wait.csv","frame,stamp_ns,wait_ms");
    std::string scan_file;
    while(scans>>ns>>scan_file) {
      double max_predict_wall_gap=0.,max_predict_sensor_gap=0.;
      t8p::totals={};
      need(frame<max_frames && ns>last_scan,"scan time order or frame budget");
      double wait_ms = 0.0;
      if (wait_seconds > 0 && !fs::exists(dir/scan_file)) {
        const auto wait_begin = Clock::now();
        const auto deadline = wait_begin+std::chrono::seconds(wait_seconds);
        while (!fs::exists(dir/scan_file) && Clock::now()<deadline)
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        need(fs::exists(dir/scan_file),"timed out waiting for ordered input " + scan_file);
        wait_ms = elapsed(wait_begin)*1000;
      }
      wait_log<<frame<<','<<ns<<','<<wait_ms<<'\n';
      const auto total_begin=Clock::now();
      t13::frame=frame;
      t13::protection={};
      if(!first_scan)first_scan=ns;
      const bool forked = fork_seconds >= 0 && double(ns-first_scan)*1e-9 >= fork_seconds;
      const auto prev_ns=last_scan;
      const auto previous=tracker.logged_mean();
      const auto tracker_state_previous=tracker.matrix();
      const auto first_imu=has_imu && imu_ns<=ns ? imu_ns : 0;
      last_scan=ns; int imu_n=0;
      while(has_imu&&imu_ns<=ns) {
        need(imu_ns>last_imu,"IMU time order");
        ros::Time t; t.fromNSec(imu_ns);
        if(prediction_timing){
          const auto now=Clock::now();
          if(previous_predict_wall!=Clock::time_point{})
            max_predict_wall_gap=std::max(max_predict_wall_gap,
                 std::chrono::duration<double,std::milli>(now-previous_predict_wall).count());
          if(last_imu)max_predict_sensor_gap=std::max(max_predict_sensor_gap,double(imu_ns-last_imu)*1e-6);
          previous_predict_wall=now;
        }
        { t8p::Phase phase(t8p::Predict); tracker.predict(t,acc,gyro); } last_imu=imu_ns; ++imu_n;has_imu=read_imu();
      }
      const auto read_start=Clock::now();
      const auto raw=load(dir/scan_file);
      const auto voxel_start=Clock::now();
      const auto scan=downsample(raw);
      const double voxel_ms=elapsed(voxel_start)*1000;
      const double load_ms=std::chrono::duration<double,std::milli>(voxel_start-read_start).count(); ros::Time stamp;stamp.fromNSec(ns);
      record_cloud("SOURCE",ns,*scan);
      if(t5_mode&&frame==warm){
        t5_seed<<frame<<','<<ns<<','<<type<<','<<t5_delta<<',';
        list(t5_seed,tracker.logged_mean());t5_seed<<',';list(t5_seed,tracker.covariance());t5_seed<<'\n';
        const float lateral=t10::option("T11_INJECTION_AXIS","X")=="Y"?1.f:0.f;
        const Eigen::Vector3f offset(float(t5_delta)*(1.f-lateral),float(t5_delta)*lateral,0);
        if(type=="STATE")tracker.research_translate_mean(offset);
        else if(type=="OPTIMIZER")tracker.research_guess_shift=offset;
        else throw std::runtime_error("unknown injection protocol");
      }
      Pose pred=tracker.matrix(),base=pred;
      int iter=0,co=0; double probability=0,normal_s=0;
      bool converged=false,weak=false,risk=false;std::string trigger="NONE",proposal="NATIVE",actual="NATIVE";
      const auto cov_before=tracker.covariance();
      std::vector<q1::PointScore> native_points;
      Score base_score;Mat6 native_h=Mat6::Zero();Diagnostic info;
      Geometry geo;
      Timings timings;double search_s=0,view_s=0,refine_s=0,decision_s=0;
      std::string refinement="NOT_RUN";
      const auto before=tracker.map_updates;
      auto t4_return=Clock::time_point{};
      const auto ndt_begin=Clock::now();
      tracker.direction_action='N';
      t10::native.valid=false;
      if(mode!="A") tracker.decision_hook=[&](const Pose& initial,Pose& update) {
        normal_s=elapsed(ndt_begin); const auto begun=Clock::now();
        const auto within=[&](){return elapsed(begun)<limit;};
        pred=initial;base=update;
        if(gicp_baseline){
          converged=registration->hasConverged();
          t4_return=Clock::now();
          if(!base.allFinite()||!converged){actual="PROPAGATE";return false;}
          return true;
        }
        iter=ndt->getFinalNumIteration();converged=ndt->hasConverged();probability=ndt->getTransformationProbability();
        if(!base.allFinite()) {proposal="INVALID_NATIVE";actual="PROPAGATE";return false;}
        if(!t10::light_diagnostics||!t5_mode){
          t8p::Phase phase(t8p::Diagnostics);
          base_score=ndt->fixed(*scan,base,&native_points);
          ndt->oracle(scan,base,1,&native_h);
        }else{
          base_score.associated=t10::native.hits;
          base_score.native=probability*ndt->getInputSource()->size();
          native_h=t10::native.h;
        }
        if(t5_mode){
          t10::risk.observe(probability,
                            double(t10::native.hits)/std::max<std::size_t>(1,scan->size()),converged);
          if(frame<warm||t5_arm=='A'){
            t4_return=Clock::now();
            return true;
          }
          const double now=ns*1e-9;
          const double dt=t4_last_time>0.?now-t4_last_time:.10;
          if(t4_last_time>0.&&dt>0.)
            t4_speed=(initial.block<3,1>(0,3)-t4_previous.block<3,1>(0,3)).norm()/dt;
          t4_previous=initial;t4_last_time=now;
          t5::Result z;
          if(t5_arm=='J'||t5_arm=='K'){
            const auto begin=Clock::now();
            const auto small=t3::voxel(raw,.20);
            const auto stats=t3::geometry(*small,base,t3_map->pairs(*small,base));
            z.ratio=stats.ratio;z.axis=stats.axis;z.geometry_hits=stats.count;
            z.trigger=z.ratio<.05&&stats.count>=250;
            z.det_s=elapsed(begin);
            if(z.trigger){
              tracker.direction_action=t5_arm;
              tracker.direction_axis=z.axis.cast<float>();
            }
            direction_log<<frame<<','<<ns<<','<<t5_arm<<','<<tracker.direction_action<<','
              <<z.ratio<<','<<z.geometry_hits<<','
              <<z.axis.dot((base.block<3,1>(0,3)-initial.block<3,1>(0,3)).cast<double>())<<','
              <<z.axis.x()<<','<<z.axis.y()<<','<<z.axis.z()<<','<<z.det_s<<'\n';
          }else if(t5_arm=='G'){
            auto prior=t4::decide(*t3_native,*t3_map,raw,scan,base,initial,'F',t4_speed,dt);
            z.final=prior.final;z.admitted=prior.admitted;z.trigger=prior.trigger;z.ratio=prior.ratio;z.axis=prior.axis;
            z.det_s=prior.detect_s;z.bank.t0=prior.bank_s;z.coarse_s=prior.profile_s+prior.selection_s;
            z.fine_s=prior.fine_s;z.guard_s=prior.guard_s;z.geometry_hits=prior.hits;
            z.coarse_points=prior.retained;z.state="FROZEN_T4";z.switched=prior.switched;
          }else{
            const auto path=dir/(scan_file+".origins");
            std::vector<Eigen::Vector3f> origins;
            if(fs::is_regular_file(path)){
              std::ifstream values(path,std::ios::binary);
              origins.resize(raw->size());
              for(auto& p:origins)values.read(reinterpret_cast<char*>(p.data()),3*sizeof(float));
              need(bool(values)&&values.peek()==std::char_traits<char>::eof(),"beam origin sidecar differs from point cloud");
            }
            z=t5::decide(*t3_native,*t3_map,t5_surface.get(),raw,scan,base,initial,
                         cov_before.topLeftCorner<3,3>().cast<double>(),t5_arm,t4_speed,dt,
                         origins.empty()?nullptr:&origins);
          }
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted&&z.final.allFinite()){
            update=z.final;actual=proposal="T5_"+z.state;
          }
          t5_log<<frame<<','<<ns<<','<<t5_arm<<','<<z.trigger<<','<<z.admitted<<','<<z.switched<<','<<(z.admitted&&z.switched)<<','
                <<z.state<<','<<z.final_check<<','<<z.ratio<<','<<z.geometry_hits<<','<<z.coarse_points<<','<<z.bank.slots.size()<<','<<z.modes.size()<<','
                <<z.bank.sigma<<','<<z.bank.radius<<','<<z.bank.extended<<','<<z.bank.outward<<','<<z.det_s<<','<<z.coarse_s<<','<<z.bank.t0<<','
                <<z.geom_s<<','<<z.fine_s<<','<<z.guard_s<<','<<z.strong_m<<','<<z.rotation_deg<<','<<z.strong_cost<<','<<z.fit.retention<<',';
          list(t5_log,update);t5_log<<'\n';
          for(const auto& q:z.pairs){
            const auto& c=std::get<2>(q);
            t5_pairs<<frame<<','<<std::get<0>(q)<<','<<std::get<1>(q)<<','<<c.common<<','<<c.count<<','<<c.blocks<<','<<c.physical<<','
                    <<c.positive<<','<<c.ea<<','<<c.eb<<','<<c.without_best<<','<<c.max_share<<','<<c.better()<<'\n';
          }
          auto archive=[&](const auto& data,const char* kind){
            for(std::size_t i=0;i<data.size();++i){
              const auto& q=data[i];
              t5_bank<<frame<<','<<kind<<','<<i<<','<<q.u<<','<<q.cost<<','<<q.kkt<<',';
              list(t5_bank,t3_native->transform(q.x));t5_bank<<'\n';
            }
          };
          phase_log<<frame<<','<<ns<<','<<t10::risk.state<<','<<t10::risk.reason
                   <<','<<z.axis.x()<<','<<z.axis.y()<<','<<z.axis.z()<<','<<z.trigger<<','<<z.admitted
                   <<','<<(z.admitted&&z.switched)<<','
                   <<(z.state=="PROBE_NO_COMPETITIVE_MODE"?"probe":z.trigger?"full":
                       t10::risk.state==1?"weak_low_risk":"normal")<<'\n';
          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");
          if(std::getenv("T4_VISUALIZE")){
            std::ofstream risk_file(out/("t10_risk_"+std::to_string(frame)+".txt"));
            risk_file<<t10::risk.state<<' '<<t10::risk.reason<<' '
                     <<z.axis.x()<<' '<<z.axis.y()<<' '<<z.axis.z()<<' '
                     <<z.trigger<<' '<<z.admitted<<' '<<z.final_check<<'\n';
          }
          if(z.trigger&&std::getenv("T4_VISUALIZE")){
            const auto dir=out/("r2_"+std::to_string(frame));
            fs::create_directories(dir);
            std::ofstream event(dir/"t9_recovery.txt");
            event<<z.state<<' '<<z.final_check<<' '<<(z.admitted&&z.switched)
                 <<' '<<t10::risk.state<<' '<<t10::risk.reason<<'\n';
            std::ofstream slots(dir/"slots.tsv");
            const auto& c=z.modes;
            for(std::size_t i=0;i<c.size();++i){
              const auto P=t3_native->transform(c[i].x);
              slots<<i<<' '<<c[i].u<<' '<<-c[i].cost<<' '<<c[i].kkt;
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<P(a,b);
              slots<<'\n';
            }
            if(c.empty()){
              slots<<"0 0 0 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<update(a,b);
              slots<<'\n';
            }
            std::ofstream axis(dir/"axis.tsv"),pred_map(dir/"pred.tsv");
            axis<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\n";
            pred_map<<base<<'\n';
          }
          decision_s=elapsed(begun);
          t4_return=Clock::now();
          return true;
        }
        if(t4_mode){
          const double now=ns*1e-9;
          const double dt=t4_last_time>0.?now-t4_last_time:.10;
          if(t4_last_time>0.&&dt>0.)
            t4_speed=(initial.block<3,1>(0,3)-t4_previous.block<3,1>(0,3)).norm()/dt;
          t4_last_time=now;t4_previous=initial;
          const auto z=t4::decide(*t3_native,*t3_map,raw,scan,base,initial,mode.back(),t4_speed,dt);
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted&&z.final.allFinite()){
            update=z.final;actual=proposal="T4_FINE";
          }
          t4_log<<frame<<','<<ns<<','<<z.trigger<<','<<z.admitted<<','<<z.ratio<<','<<z.hits<<','<<z.retained<<','<<z.fine.pass<<','
                <<z.guard<<','<<z.switched<<','<<(z.switched&&z.admitted)<<','<<z.grid.size()<<','<<z.comparisons.size()+!z.grid.empty()<<','
                <<z.fine.before<<','<<z.fine.after<<','<<z.fine.retention<<','<<z.guard_m<<','<<z.guard_deg<<','<<z.guard_cost<<','
                <<z.detect_s<<','<<z.selection_s<<','<<z.profile_s<<','<<z.bank_s<<','<<z.compare_s<<','<<z.fine_s<<','<<z.guard_s<<','<<z.fine.queries<<',';
          list(t4_log,z.coarse);t4_log<<',';list(t4_log,update);t4_log<<'\n';
          for(std::size_t i=0;i<z.grid.size();++i){
            const auto& k=z.grid[i];t4_bank<<frame<<','<<i<<','<<k.u<<','<<k.cost<<','<<k.kkt<<',';
            list(t4_bank,t3_native->transform(k.x));t4_bank<<'\n';
          }
          for(const auto& row:z.comparisons){
            const auto& c=row.second;t4_compare<<frame<<','<<row.first<<','<<c.common<<','<<c.detail<<','<<c.blocks<<','<<c.diff_blocks<<','
              <<c.all<<','<<c.fine<<','<<c.reliable<<','<<c.reliable_base<<'\n';
          }
          if(z.trigger){
            const auto event=out/("r2_"+std::to_string(frame));
            fs::create_directories(event);
            if(std::getenv("T4_VISUALIZE")&&z.coarse_source){
              const auto source=t4::fine_source(*raw);
              const auto base_to_map=z.coarse;
              t3::Cloud retained,removed,query_hits,map_hits;
              std::vector<unsigned char> selected(source->size());
              for(const auto& sample:z.fine.selected)selected[sample.id]=1;
              for(const auto& hit:z.fine.original){
                auto p=(*source)[hit.id];
                p.getVector3fMap()=base_to_map.block<3,3>(0,0)*p.getVector3fMap()+base_to_map.block<3,1>(0,3);
                if(selected[hit.id])retained.push_back(p);
                else removed.push_back(p);
                if(hit.detail&&selected[hit.id]){
                  query_hits.push_back(p);
                  p.getVector3fMap()=hit.q.cast<float>();
                  map_hits.push_back(p);
                }
              }
              const auto save=[&](const std::string& name,const t3::Cloud& cloud){
                if(!cloud.empty())pcl::io::savePCDFileBinary((event/(name+".pcd")).string(),cloud);
              };
              save("strong",*z.coarse_source);
              save("retained",retained);
              save("removed",removed);
              save("matches_scan",query_hits);
              save("matches_map",map_hits);
            }
            std::ofstream slots(event/"slots.tsv");
            std::ofstream axis_file(event/"axis.tsv");
            std::ofstream pred_file(event/"pred.tsv");
            axis_file<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\n";
            pred_file<<base<<'\n';
            for(std::size_t i=0;i<z.grid.size();++i){
              const auto& k=z.grid[i];const auto pose=t3_native->transform(k.x);
              slots<<i<<' '<<k.u<<' '<<-k.cost<<' '<<k.kkt;
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<pose(a,b);
              slots<<'\n';
            }
            if(z.grid.empty())for(const auto& pose:{base,z.coarse,update}){
              slots<<"0 0 0 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<pose(a,b);
              slots<<'\n';
            }
          }
          decision_s=elapsed(begun);
          t4_return=Clock::now();
          return true;
        }
        if(t3_mode){
          const auto z=t3::decide(*t3_native,*t3_map,raw,scan,base,initial,mode);
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted && z.fine.allFinite()){
            update=z.fine; actual=proposal="T3_FINE";
          }
          if(z.admitted || z.trigger){
            const auto event=out/("r2_"+std::to_string(frame));
            fs::create_directories(event);
            std::ofstream cand(event/"slots.tsv");
            std::ofstream axis_file(event/"axis.tsv");
            axis_file<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\n";
            std::ofstream pred_file(event/"pred.tsv");
            pred_file<<base<<'\n';
            int k=0;
            for(const auto& p:{base,z.coarse,z.fine}){
              cand<<k++<<" 0 "<<base_score.native<<" 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)cand<<' '<<p(a,b);
              cand<<'\n';
            }
          }
          t3_log<<frame<<','<<ns<<','<<mode<<','<<z.trigger<<','<<z.admitted<<','<<z.ratio<<','<<z.hits<<','<<z.retained<<','<<z.coarse_steps<<','
                <<z.finest<<','<<z.selection<<','<<z.coarse_s<<','<<z.fine_s<<','<<z.weak_shift<<','<<z.strong_shift<<','<<z.same_u_cost_delta<<',';
          list(t3_log,z.coarse);t3_log<<',';list(t3_log,z.fine);t3_log<<'\n';
          decision_s=elapsed(begun);
          return true;
        }
        if(mode!="OFF") {
          info=local_information(*ndt,*scan,base,native_points);
          weak=info.eigen[0]<.01*std::max(1e-12,info.eigen[5]);
          const auto support=double(base_score.associated)/scan->size();
          risk=!converged||iter<=0||support<.75||distance(pred,base)>.20||angle(pred,base)>4;
          if(frame==force)trigger="FORCED";
          else if(risk)trigger="NATIVE_RISK";
          else if(weak)trigger="LOCAL_WEAK";
          if(mode=="R2_NATIVE"||mode=="R2_FINE"||mode.rfind("R4_",0)==0) {
            const double jump=angle(pred,base);
            if(jump>15. || weak || frame==force) {
              trigger=jump>15.?"ROTATION_JUMP":weak?"LOCAL_WEAK":"FORCED";
              const auto anchor_score=searcher.fixed(*scan,pred,&native_points);
              if(anchor_score.associated<24) {
                r2<<frame<<','<<trigger<<",0,0,0,-1,NATIVE_LOW_ANCHOR,"<<elapsed(begun)<<',';list(r2,base);r2<<'\n';
                return true;
              }
              const auto anchor_info=local_information(searcher,*scan,pred,native_points);
              int calls=0,win=-1;
              const char* configured=std::getenv("R2_SEARCH_S");
              const double search_limit=configured?std::stod(configured):1.5;
              need(search_limit>0&&search_limit<=5,"invalid R2_SEARCH_S");
              const char* variant=std::getenv("R3_BANK");
              const int bank=variant?std::stoi(variant):0;
              const double rot_fraction=anchor_info.basis.col(0).tail<3>().squaredNorm();
              // Same IMU innovation as the trigger, in the existing 5 m/rad chart.
              const double radius=(bank>0 && jump>15. && rot_fraction>.5)?
                    std::clamp(5.*jump/57.29577951308232*.70,.50,1.65):.50;
              const bool guided=mode.rfind("R4_",0)==0;
              auto slots=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,limit),calls,guided?.50:radius,guided?0:bank);
              int default_slot=-1;
              if(!slots.empty()&&guided) {
                auto base_it=std::max_element(slots.begin(),slots.end(),[](const auto& a,const auto& b){return a.reward<b.reward;});
                const Pose fallback=base_it->t;
                if(radius>.51) {
                  const auto extra=r2_search(searcher,*scan,pred,anchor_info,std::min(search_limit,std::max(.0,limit-elapsed(begun))),calls,radius,0);
                  for(const auto& c:extra) {
                    auto same=std::find_if(slots.begin(),slots.end(),[&](const auto& x) {
                      return distance(x.t,c.t)<.018 && angle(x.t,c.t)<.20;
                    });
                    if(same==slots.end())slots.push_back(c);
                  }
                }
                std::stable_sort(slots.begin(),slots.end(),[](const auto& a,const auto& b){return a.u<b.u;});
                reassign_modes(slots,.20);
                for(int i=0;i<int(slots.size());++i)if((slots[i].t.array()==fallback.array()).all()){default_slot=i;break;}
                need(default_slot>=0,"R4 lost H0 anchor");
              }
              std::set<int> modes;
              for(const auto& c:slots) modes.insert(c.mode);
              if(!slots.empty()) {
                win=int(std::max_element(slots.begin(),slots.end(),[](const auto& a,const auto& b){
                  return a.reward<b.reward;
                })-slots.begin());
                if(guided&&mode!="R4_B2")win=default_slot;
                Pose pick=slots[win].t;
                actual=proposal="R2_SUBSPACE";
                const auto event=out/("r2_"+std::to_string(frame));
                fs::create_directory(event);
                std::ofstream f(event/"slots.tsv");
                f<<std::setprecision(12);
                for(const auto& c:slots) {
                  f<<c.mode<<' '<<c.u<<' '<<c.reward<<' '<<c.support;
                  for(int i=0;i<4;++i)for(int j=0;j<4;++j)f<<' '<<c.t(i,j);
                  f<<'\n';
                }
                f.close();
                {
                  std::ofstream axis_file(event/"axis.tsv");
                  axis_file<<std::setprecision(12)<<anchor_info.basis.col(0).transpose()<<'\n';
                }
                if(guided) {
                  std::ofstream default_file(event/"base.txt");default_file<<default_slot<<'\n';default_file.close();
                }
                if(guided&&mode!="R4_B2") {
                  if(std::getenv("R3_EXPORT_STRONG"))
                    pcl::io::savePCDFileBinary((event/"strong.pcd").string(),*scan);
                  std::ofstream predfile(event/"pred.tsv");
                  predfile<<std::setprecision(14)<<pred<<'\n';predfile.close();
                  const char* address=std::getenv("R3_SOCKET");
                  need(address!=nullptr,"R3_SOCKET required");
                  std::string arm="D0";
                  if(mode=="R4_D")arm="D1";
                  if(mode=="R4_E")arm="D2";
                  if(mode=="R4_F")arm="D5";
                  if(mode=="R4_G")arm="D5J";
                  if(ask_r3(address,event,fs::absolute(dir/scan_file),arm,limit-elapsed(begun))&&within()) {
                    std::ifstream result(event/"winner.tsv");
                    int choice=-1;
                    Pose v;
                    bool ok=bool(result>>choice);
                    for(int i=0;i<4;++i)for(int j=0;j<4;++j)ok=ok&&bool(result>>v(i,j));
                    if(ok&&choice>=0&&choice<int(slots.size())&&v.allFinite()&&distance(v,slots[choice].t)<=.11&&angle(v,slots[choice].t)<=2.) {
                      pick=v;win=choice;actual=proposal=mode;
                    }
                  }
                }
                if(mode=="R2_FINE") {
                  const char* fine_map=std::getenv("R2_FINE_MAP");
                  need(fine_map!=nullptr,"R2_FINE_MAP required");
                  const double left=limit-elapsed(begun);
                  if(left>.1) {
                    const std::string command="OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 timeout "+std::to_string(left)
                        +" /usr/bin/python3 "+quote(helper)+" "+quote(event)+" "+quote(fs::absolute(dir/scan_file))
                        +" "+quote(fine_map)+" > "+quote(event/"fine.log")+" 2>&1";
                    if(std::system(command.c_str())==0 && within()) {
                      std::ifstream result(event/"winner.tsv");
                      int choice=-1;
                      Pose validated;
                      bool ok=bool(result>>choice);
                      for(int i=0;i<4;++i)for(int j=0;j<4;++j)ok=ok&&bool(result>>validated(i,j));
                      if(ok&&choice>=0&&choice<int(slots.size())&&validated.allFinite()&&
                         distance(validated,slots[choice].t)<=.08&&angle(validated,slots[choice].t)<=1.) {
                        pick=validated;win=choice;actual=proposal="R2_FINE";
                      }
                    }
                  }
                }
                update=pick;
              }
              search_s=elapsed(begun);
              r2<<frame<<','<<trigger<<','<<calls<<','<<slots.size()<<','<<modes.size()<<','<<win<<','<<actual<<','<<search_s<<',';
              list(r2,update);r2<<'\n';
            }
            return true;
          }
          if(mode=="Q10B_ICP_CONTROL") {
            const double jump=angle(initial,update);
            if(jump>15.) {
              trigger="ROTATION_JUMP_DIAGNOSTIC";
              const auto event=out/("pointplane_"+std::to_string(frame));
              fs::create_directory(event);
              const auto seedfile=event/"seed.txt", resultfile=event/"result.txt";
              std::ofstream s(seedfile);
              s<<std::setprecision(17)<<tracker_state_previous<<'\n';s.close();
              const auto command="OPENBLAS_NUM_THREADS=1 timeout 4s /usr/bin/python3 "+quote(helper)+" "+
                quote(fs::absolute(dir/scan_file))+" "+quote(seedfile)+" "+quote(resultfile)+
                " > "+quote(event/"job.log")+" 2>&1";
              const auto start=Clock::now();
              int support=0,steps=0;
              if(std::system(command.c_str())==0) {
                Pose candidate;
                std::ifstream result(resultfile);
                bool ok=bool(result>>support>>steps);
                for(int a=0;a<4;++a)for(int c=0;c<4;++c)ok=ok&&bool(result>>candidate(a,c));
                if(ok&&support>=30&&candidate.allFinite()){
                  update=candidate;proposal="ICP_CONTROL";actual=proposal;
                }
              }
              interventions<<frame<<','<<ns<<','<<jump<<','<<actual<<','<<support<<','<<steps<<','<<elapsed(start)<<'\n';
            }
            decision_s=elapsed(begun);
            return true;
          }
          auto assemble_fine=[&](){
            Cloud fine=*raw;
            for(const auto& prior:history){
              Cloud aligned;
              const Pose relative=base.inverse()*prior.second;
              pcl::transformPointCloud(*prior.first,aligned,relative);
              fine+=aligned;
            }
            return fine;
          };
          if(local_only&&(weak||frame==force)){
            ++searches;
            const auto gv=Clock::now();
            const std::vector<Candidate> sole{{pred,base,false,base_score,iter}};
            geo=geometry(out/("event_"+std::to_string(frame)),helper,map,*scan,sole,limit-elapsed(begun),
                         geometry_policy,assemble_fine());
            view_s=elapsed(gv);
          }
          if(!local_only&&trigger!="NONE"&&mode!="B"&&searches<3){
            ++searches;const auto tick=Clock::now();
            try {
              Grid grid(searcher,*scan,timings);grid.budget=within;
              Frame f{std::to_string(frame),map,dir/scan_file,pred,base};
              if(style=="S3")makeS3(grid,f);
              else grid.lattice(base,"ndt","base",10,5,.2,1.,false);
              auto sel=extract(grid.trials,f.id,style,peak_meta,timings,{});
              search_s=elapsed(tick);
              std::vector<Candidate> pool;
              if(converged&&iter>0&&base_score.associated*2>=scan->size())pool.push_back({pred,base,false,base_score,iter});
              std::vector<int> extras;
              for(int metric:{0,1}) for(int k:diverse(peaks(grid.trials,metric),grid.trials,3)) {
                if(std::find(extras.begin(),extras.end(),k)==extras.end())extras.push_back(k);
              }
              searcher.setInputSource(scan);
              for(int k:extras) {
                if(timings.alignCalls>=2||!within())break;
                const Trial& trial=grid.trials[k];
                if(!pool.empty()&&close(trial.pose,base))continue;
                Cloud matched; searcher.align(matched,trial.pose);++timings.alignCalls;
                const Pose end=searcher.getFinalTransformation();
                if(!searcher.hasConverged()||searcher.getFinalNumIteration()<=0||!end.allFinite())continue;
                const auto score=searcher.fixed(*scan,end);
                if(score.associated*2<scan->size())continue;
                if(std::any_of(pool.begin(),pool.end(),[&](const Candidate& c){return close(c.end,end);}))continue;
                pool.push_back({trial.pose,end,trial.boundary,score,searcher.getFinalNumIteration()});
              }
              if(pool.empty()) {
                geo.status="NO_VALID_MODE";
                throw std::runtime_error("no valid mode");
              }
              if(pool.size()<2)geo.status="NO_INDEPENDENT_CANDIDATE";
              else if(mode!="C"){
                const auto gv=Clock::now();
                const Cloud fine=fine_enabled?assemble_fine():Cloud{};
                geo=geometry(out/("event_"+std::to_string(frame)),helper,map,*scan,pool,limit-elapsed(begun),geometry_policy,fine);
                view_s=elapsed(gv);
              }
              std::vector<double> total,first,second;
              for(std::size_t k=0;k<pool.size();++k){
                std::vector<PointScore> data;searcher.fixed(*scan,pool[k].end,&data);
                double max_sum=0,mean_sum=0,sub=0,ha=0,hb=0;
                for(const auto& p:data){
                  double m=0;for(const auto& v:p.neighborhoods)m=std::max(m,v.score);
                  max_sum+=m;mean_sum+=p.total/std::max<std::size_t>(1,p.neighborhoods.size());
                }
                for(int i:geo.ids){
                  sub+=data[i].total;
                  ((*scan)[i].y<0?ha:hb)+=data[i].total;
                }
                total.push_back(sub);first.push_back(ha);second.push_back(hb);
                candidates<<frame<<','<<ns<<','<<k<<','<<(k?"GRID_FIT":"NATIVE")<<','<<pool[k].boundary<<','<<pool[k].iterations<<','<<pool[k].score.associated
                   <<','<<pool[k].score.native<<','<<max_sum<<','<<mean_sum<<','<<pool[k].score.park<<','<<sub<<','<<geo.ids.size()<<','<<ha<<','<<hb<<',';
                list(candidates,pool[k].start);candidates<<',';list(candidates,pool[k].end);candidates<<'\n';
              }
              auto winner=std::max_element(total.begin(),total.end())-total.begin();
              const auto full=std::max_element(pool.begin(),pool.end(),[](const auto& a,const auto& b){return a.score.native<b.score.native;})-pool.begin();
              ranking<<frame<<','<<ns<<','<<full<<','<<winner<<','<<geo.ids.size()<<'\n';
              auto unique_lead=[&](const std::vector<double>& v){
                for(std::size_t j=0;j<v.size();++j)if(j!=static_cast<std::size_t>(winner)&&v[winner]<=v[j]+1e-9)return false;
                return true;
              };
              const bool fine_valid=fine_enabled&&geo.fine_candidate>=0&&
                static_cast<std::size_t>(geo.fine_candidate)<pool.size()&&std::isfinite(geo.axial)&&
                std::abs(geo.axial)<=.45&&geo.axis.allFinite()&&std::abs(geo.axis.norm()-1)<1e-4;
              if(fine_valid)winner=geo.fine_candidate;
              const bool reliable=fine_valid||(!fine_enabled&&pool.size()>1&&geo.ids.size()>=64&&geo.blocks>=5&&
                 unique_lead(total)&&unique_lead(first)&&unique_lead(second)&&!pool[winner].boundary);
              Pose seed=pool[winner].end;
              if(fine_valid)seed.topRightCorner<3,1>()+=seed.topLeftCorner<3,3>()*geo.axis*geo.axial;
              if(reliable&&within()) {
                const auto begin_ref=Clock::now();
                Cloud refined;searcher.align(refined,seed);
                const Pose terminal=searcher.getFinalTransformation();
                const auto moved=distance(terminal,seed),ang=angle(terminal,seed);
                bool escape=moved>.25||ang>2;
                for(std::size_t j=0;j<pool.size();++j)if(j!=static_cast<std::size_t>(winner)&&close(terminal,pool[j].end))escape=true;
                const auto rr=terminal.allFinite()?searcher.fixed(*scan,terminal):Score{};
                const bool accepted=within()&&terminal.allFinite()&&searcher.hasConverged()&&searcher.getFinalNumIteration()>0&&
                    rr.associated*2>=scan->size()&&!escape;
                refinement=accepted?"PASSED":"REJECTED";
                refining<<frame<<','<<ns<<','<<winner<<','<<searcher.hasConverged()<<','<<searcher.getFinalNumIteration()<<','
                        <<moved<<','<<ang<<','<<escape<<','<<pool[winner].score.native<<','<<rr.native<<',';
                list(refining,seed);refining<<',';list(refining,terminal);refining<<',';
                list(refining,accepted?terminal:seed);refining<<'\n';
                if(within()){
                  proposal=accepted?"REFINED":"CANDIDATE";
                  if(active) update=accepted?terminal:seed;
                }
                refine_s=elapsed(begin_ref);
              } else if(geo.status=="OK")geo.status=geo.ids.size()<64?"LOW_SUPPORT":"REVIEW_DISAGREEMENT";
            } catch(const std::runtime_error& e) {
              search_s=elapsed(tick);
              const std::string reason=e.what();
              if(reason=="search deadline")geo.status="SEARCH_TIMEOUT";
              else if(reason!="no valid mode")throw;
            }
          }
          if(active)actual=proposal;
        }
        decision_s=elapsed(begun);
        t4_return=Clock::now();
        return actual!="PROPAGATE";
      };
      if(protect){
        const auto normal_hook=tracker.decision_hook;
        tracker.decision_hook=[&,normal_hook](const Pose& initial,Pose& update){
          if(normal_hook && !normal_hook(initial,update))return false;
          const auto shape=t10::native_spectrum();
          if(actual!="NATIVE" || !shape.valid || !converged || shape.eigen[1]<=0. ||
             shape.eigen[0]>.5*shape.eigen[1] || !prev_ns || ns-prev_ns>150000000) return true;
          const auto axis=shape.axis.cast<float>().eval();
          const auto step=axis.dot(initial.block<3,1>(0,3)-previous.head<3>());
          const auto speed=axis.dot(tracker.vel());
          const auto variance=axis.dot(cov_before.block<3,3>(3,3)*axis);
          if(std::abs(step)>1e-6f && step*speed>0.f && speed*speed>std::max(0.f,variance)){
            t13::protection.axis=axis;
            t13::protection.step=step;
          }
          return true;
        };
      }
      const auto predicted=tracker.logged_mean();
      if(forked && fork_mode=="IMU"){
        actual="PROPAGATE";
      }else{
        if(forked && fork_mode=="SHADOW"){
          const auto normal_hook=tracker.decision_hook;
          tracker.decision_hook=[&](const Pose& initial, Pose& update){
            if(normal_hook)normal_hook(initial,update);
            actual="PROPAGATE";
            return false;
          };
        }
        m1::Selection chosen;
        if (ndt) chosen=m8::sampler(*ndt,scan,pred,m1_method,m1_seed,rms_lambda);
        else chosen.selected=scan;
        const auto actual_scan=chosen.selected;
        if(m1_method!="OFF" && t10::option("M1_VISUAL","0")=="1") {
          Cloud discarded;
          discarded.reserve(chosen.removed.size());
          for(int id:chosen.removed) discarded.push_back((*scan)[id]);
          auto save=[&](const char* kind,const Cloud& points) {
            std::ofstream xyz(out/(std::to_string(ns)+kind+".xyz"),std::ios::binary);
            for(const auto& p:points) {
              const float q[3]={p.x,p.y,p.z};
              xyz.write(reinterpret_cast<const char*>(q),sizeof(q));
            }
            if(!xyz) throw std::runtime_error("M1 visualization output failed");
          };
          save("_keep",*actual_scan);
          save("_drop",discarded);
        }
        const auto align_start=Clock::now();
        
        int n1=-1,n05=-1,i1=-1,i05=-1,p1=-1,p05=-1;
        double delta=-1; bool ok1=false,ok05=false;std::string pick="REJECT";
        auto original6=tracker.decision_hook;
        tracker.decision_hook=[&](const Pose& initial,Pose& t){
          if(!original6(initial,t))return false;
          int hits=ndt->support(*actual_scan,t);
          bool ok=ndt->valid(t,hits);
          if(arm6=="B"){n05=hits;i05=ndt->getFinalNumIteration();ok05=ok;if(ok)pick="FINE";else actual="PROPAGATE";return ok;}
          n1=hits;i1=ndt->getFinalNumIteration();ok1=ok;
          if(!ok&&cascade){actual="PROPAGATE";return false;}
          pick="COARSE";
          if(!cascade)return true;
          if(arm6=="D"){
            p1=ndt->support(*actual_scan,t,true);p05=second->support(*actual_scan,t,true);
            int n=std::min<int>(1024,actual_scan->size());
            if(2*p1>=n||p05<250||2*p05<=n)return true;
          }
          Cloud tmp;
          second->setInputSource(actual_scan);second->align(tmp,t);
          Pose u=second->getFinalTransformation();i05=second->getFinalNumIteration();
          if(u.allFinite()){
            delta=(t-u).block<3,1>(0,3).norm();
            n05=second->support(*actual_scan,u);
            ok05=second->valid(u,n05);
            if(ok05){t=u;pick="FINE";}
          }
          return true;
        };
        tracker.correct(stamp,actual_scan);
        tracker.decision_hook=original6;
        detail6<<frame<<','<<ns<<','<<actual_scan->size()<<','<<n1<<','<<n05<<','<<i1<<','<<i05<<','<<ok1<<','<<ok05<<','<<delta<<','<<p1<<','<<p05<<','<<pick<<','<<tracker.map_updates-before<<','<<elapsed(align_start)*1000<<std::endl;

        const double correction_ms=elapsed(align_start)*1000;
        if (ndt) {
          base=ndt->getFinalTransformation();
          iter=ndt->getFinalNumIteration();
          probability=ndt->getTransformationProbability();
          converged=ndt->hasConverged();
        }
        m8_timing<<frame<<','<<ns<<','<<scan->size()<<','<<actual_scan->size()<<','<<chosen.selection_ms<<','
          <<chosen.query_ms<<','<<t8p::totals[t8p::Native][t8p::Wall]*1e-6<<','<<correction_ms<<','<<converged<<','<<iter<<','<<chosen.fallback<<'\n';
        if(m1_method!="OFF") m1_log<<frame<<','<<ns<<','<<scan->size()<<','<<actual_scan->size()<<','
          <<chosen.selection_ms<<','<<chosen.query_ms<<','<<chosen.queries<<','<<chosen.worst<<','
          <<chosen.weak<<','<<chosen.fallback<<','<<tracker.map_updates-before<<','<<elapsed(align_start)*1000<<'\n'<<std::flush;
      }
      if(t4_return!=Clock::time_point{})t4_filter_time<<frame<<','<<elapsed(t4_return)<<'\n';
      if(mode=="A"){
        normal_s=elapsed(ndt_begin);
        base=ndt->getFinalTransformation();iter=ndt->getFinalNumIteration();converged=ndt->hasConverged();
        probability=ndt->getTransformationProbability();base_score=ndt->fixed(*scan,base);
        ndt->oracle(scan,base,1,&native_h);
      }
      if(protect)protection_log<<frame<<','<<ns<<','<<t13::protection.inflation
        <<','<<t13::protection.axis.x()<<','<<t13::protection.axis.y()<<','<<t13::protection.axis.z()
        <<','<<t13::protection.step<<'\n';
      const auto updates=tracker.map_updates-before;
      need(updates<=1,"duplicate physical UKF correction");
      need((updates==0)==(actual=="PROPAGATE"),"UKF commit disagrees with policy");
      if(fine_enabled&&base.allFinite()){
        history.emplace_back(raw,base);
        if(history.size()>19)history.pop_front();
      }
      const Pose post=tracker.matrix(); const auto cov_after=tracker.covariance();
      states<<frame<<','<<ns<<','<<prev_ns<<','<<first_imu<<','<<last_imu<<',';
      list(states,previous); states<<','; list(states,predicted); states<<',';
      list(states,tracker.logged_mean()); states<<'\n';
      poses<<frame<<','<<ns<<','<<last_imu<<','<<imu_n<<','<<iter<<','<<converged<<','<<probability<<','<<scan->size()<<','<<base_score.associated
           <<','<<updates<<','<<tracker.last_correction_time().toNSec()<<','<<base_score.native<<','<<normal_s<<','<<elapsed(total_begin);
      pose_csv(poses,pred);pose_csv(poses,base);pose_csv(poses,post);poses<<'\n';
      const auto count=(info.eigen.array()<.01*std::max(1e-12,info.eigen[5])).count();
      diagnostics<<frame<<','<<ns<<','<<weak<<','<<(mode=="A"||mode=="OFF"?0:count)<<','<<risk<<',';
      list(diagnostics,info.eigen);diagnostics<<',';list(diagnostics,info.basis.leftCols(mode=="A"||mode=="OFF"?0:count));
      diagnostics<<',';list(diagnostics,info.h);diagnostics<<',';list(diagnostics,native_h);diagnostics<<',';
      list(diagnostics,cov_before);diagnostics<<',';list(diagnostics,cov_after);diagnostics<<'\n';
      actions<<frame<<','<<ns<<','<<trigger<<','<<proposal<<','<<actual<<','<<geo.status<<','<<geo.ids.size()<<','<<geo.common
         <<','<<geo.unknown<<','<<geo.blocks<<','<<geo.supported<<','<<timings.scoreCalls<<','<<timings.alignCalls<<','<<refinement<<','<<search_s
         <<','<<view_s<<','<<refine_s<<','<<decision_s<<'\n';
      if(prediction_timing)
        prediction_log<<frame<<','<<max_predict_wall_gap<<','<<max_predict_sensor_gap<<','<<imu_n<<'\n';
      stage_log<<frame<<','<<ns<<','<<load_ms<<','<<voxel_ms<<','<<(frame%20==0?t11_rss_kib():-1)<<'\n';
      poses.flush(); actions.flush(); r2.flush(); interventions.flush();
      t8p::dump(t8_log,frame);
      ++frame;
    }
    need(frame>=1&&!has_imu&&imu.eof()&&scans.eof(),"incomplete causal window");
    need(!expected_scans || frame==expected_scans,"incomplete declared scan count");
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

#endif
