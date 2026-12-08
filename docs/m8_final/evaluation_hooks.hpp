#pragma once
#include "rms.hpp"

namespace m8 {
inline rms::t_points toXYZ(const Cloud& input) {
  rms::t_points points(new pcl::PointCloud<pcl::PointXYZ>);
  points->reserve(input.size());
  for(const auto& p:input) points->push_back(pcl::PointXYZ(p.x,p.y,p.z));
  return points;
}

inline m1::Selection sampler(m1::Matcher& ndt,const Cloud::ConstPtr& scan,const Pose& predicted,
                             const std::string& method,unsigned seed,float lambda) {
  if(method=="M1" || method=="RANDOM")return m1::select(ndt,scan,predicted,method,.5,seed,true);
  const auto begin=Clock::now();
  m1::Selection choice;
  choice.original=choice.selected=scan;
  if(method=="RMS"){
    auto ids=rms::RMS(lambda).select(toXYZ(*scan));
    auto subset=Cloud::Ptr(new Cloud);
    subset->reserve(ids.size());
    for(auto id:ids)subset->push_back(scan->at(id));
    choice.selected=subset;
  }else if(method=="VOXEL_ONCE"){
    auto subset=Cloud::Ptr(new Cloud);
    pcl::VoxelGrid<Point> grid;
    grid.setLeafSize(.18f,.18f,.18f);
    grid.setInputCloud(scan);
    grid.filter(*subset);
    choice.selected=subset;
  }
  if(choice.selected->empty())throw std::runtime_error("Empty sampled NDT input");
  choice.selection_ms=elapsed(begin)*1000;
  return choice;
}

inline int calibrate(const fs::path& folder) {
  std::ifstream list(folder/"scans.tsv");
  uint64_t time;
  std::string file;
  rms::RMS rms(.004f);
  std::vector<float> values;
  for(int k=0;k<10 && list>>time>>file;++k){
    auto scan=downsample(load(folder/file));
    auto points=toXYZ(*scan);
    float lambda=rms.calibrate(points);
    values.push_back(lambda);
    std::cout<<k<<','<<scan->size()<<','<<rms.select(points).size()<<','<<lambda<<'\n';
  }
  if(values.size()!=10)throw std::runtime_error("Expected 10 development scans");
  std::sort(values.begin(),values.end());
  std::cout<<"lambda,"<<std::setprecision(9)<<(values[4]+values[5])*.5f<<'\n';
  return 0;
}

inline int bootstrap(const fs::path& dir,const fs::path& map) {
  auto target=load(map);
  auto start_scan=downsample(load(dir/"bootstrap.pcd"));
  auto earlier_scan=downsample(load(dir/"startup_check.pcd"));
  std::ifstream info(dir/"gravity.tsv");
  Eigen::Vector3f gravity,gyro;
  if(!(info>>gravity.x()>>gravity.y()>>gravity.z()>>gyro.x()>>gyro.y()>>gyro.z()))
    throw std::runtime_error("Missing causal IMU bootstrap summary");
  const auto level=Eigen::Quaternionf::FromTwoVectors(gravity.normalized(),Eigen::Vector3f::UnitZ());
  m1::Matcher ndt(target);
  ndt.setNumThreads(8);
  Point lower,upper;
  pcl::getMinMax3D(*target,lower,upper);
  Cloud probe;
  for(size_t i=0;i<1500;++i)probe.push_back((*start_scan)[i*start_scan->size()/1500]);
  struct Trial { double score; Pose pose; };
  std::vector<Trial> coarse;
  for(float x=std::ceil(lower.x/3)*3;x<=upper.x;x+=3)
    for(float y=std::ceil(lower.y/3)*3;y<=upper.y;y+=3)
      for(int k=0;k<8;++k) {
        Pose p=Pose::Identity();
        p.topLeftCorner<3,3>()=(Eigen::AngleAxisf(k*float(M_PI)/4,Eigen::Vector3f::UnitZ())*level).toRotationMatrix();
        p.topRightCorner<3,1>()<<x,y,0;
        auto score=ndt.fixed(probe,p);
        if(score.associated>=.35*probe.size())coarse.push_back({score.native,p});
      }
  std::stable_sort(coarse.begin(),coarse.end(),[](const auto& a,const auto& b){return a.score>b.score;});
  std::vector<Trial> fit;
  std::ofstream evidence(dir/"bootstrap_trials.csv");
  evidence<<"trial,coarse_score,native_score,support,total,start_x,start_y,x,y,z,yaw_rad,converged\n";
  ndt.setInputSource(start_scan);
  for(size_t i=0;i<std::min<size_t>(24,coarse.size());++i){
    Cloud aligned;
    ndt.align(aligned,coarse[i].pose);
    const Pose candidate=ndt.getFinalTransformation();
    if(!candidate.allFinite())continue;
    auto score=ndt.fixed(*start_scan,candidate);
    const auto p=candidate.topRightCorner<3,1>();
    evidence<<i<<','<<coarse[i].score<<','<<score.native<<','<<score.associated<<','<<score.total<<','
      <<coarse[i].pose(0,3)<<','<<coarse[i].pose(1,3)<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','
      <<std::atan2(candidate(1,0),candidate(0,0))<<','<<ndt.hasConverged()<<'\n';
    if(score.associated>=.35*start_scan->size()&&ndt.hasConverged())fit.push_back({score.native,candidate});
  }
  if(fit.empty())throw std::runtime_error("No causal bootstrap support");
  std::stable_sort(fit.begin(),fit.end(),[](const auto& a,const auto& b){return a.score>b.score;});
  const Pose result=fit.front().pose;
  const auto rotationBetween=[](const Pose& a,const Pose& b) {
    return Eigen::AngleAxisf(a.topLeftCorner<3,3>().transpose()*b.topLeftCorner<3,3>()).angle();
  };
  const auto competitor=std::find_if(std::next(fit.begin()),fit.end(),[&](const Trial& candidate){
    return (candidate.pose.topRightCorner<3,1>()-result.topRightCorner<3,1>()).norm()>.75f ||
           rotationBetween(result,candidate.pose)>float(M_PI)/6;
  });
  Cloud aligned;
  ndt.setInputSource(earlier_scan);
  ndt.align(aligned,result);
  const Pose earlier=ndt.getFinalTransformation();
  const double moved=(earlier.topRightCorner<3,1>()-result.topRightCorner<3,1>()).norm();
  const double rotated=rotationBetween(earlier,result);
  std::ofstream checks(dir/"bootstrap_check.csv");
  checks<<"ranked_seeds,valid_refined,top_native,separated_second,translation_m,rotation_deg,gyro_rad_s\n";
  checks<<coarse.size()<<','<<fit.size()<<','<<fit.front().score<<','
    <<(competitor==fit.end()?0.:competitor->score)<<','<<moved<<','<<rotated*180/M_PI<<','<<gyro.norm()<<'\n';
  if(!ndt.hasConverged()||moved>.15||rotated>5*M_PI/180||gyro.norm()>.15||
     (competitor!=fit.end()&&competitor->score>=fit.front().score))
    throw std::runtime_error("Causal anchor could not establish a stationary, discriminated start");
  std::ofstream anchor(dir/"anchor.tsv");
  const Eigen::Quaternionf q(result.topLeftCorner<3,3>());
  anchor<<std::setprecision(17)<<result.topRightCorner<3,1>().transpose()<<" 0 "<<q.coeffs().transpose()<<'\n';
  return 0;
}

inline int fixed(const fs::path& dir,const fs::path& map,const fs::path& schedule,float lambda) {
  m1::Matcher ndt(load(map));
  ndt.setNumThreads(8);
  std::ifstream rows(schedule);
  std::cout<<std::setprecision(13)<<"frame,method,seed,input,selected,converged,dx_m,angle_deg,score_full,selection_ms,query_ms,ndt_ms\n";
  size_t frame;
  std::string name;
  while(rows>>frame>>name){
    Pose seed;
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)if(!(rows>>seed(i,j)))throw std::runtime_error("Malformed common prediction");
    auto scan=downsample(load(dir/name));
    Pose base=Pose::Identity();
    for(const auto& method:std::vector<std::pair<std::string,unsigned>>{
        {"OFF",7},{"M1",7},{"RANDOM",7},{"RANDOM",19},{"RANDOM",31},{"VOXEL_ONCE",7},{"RMS",7}}){
      auto selected=sampler(ndt,scan,seed,method.first,method.second,lambda);
      const auto begin=Clock::now();
      ndt.setInputSource(selected.selected);
      Cloud aligned;
      ndt.align(aligned,seed);
      const auto dt=elapsed(begin)*1000;
      const Pose end=ndt.getFinalTransformation();
      if(method.first=="OFF")base=end;
      const auto delta=(end.topRightCorner<3,1>()-base.topRightCorner<3,1>()).norm();
      const auto angle=Eigen::AngleAxisf(base.topLeftCorner<3,3>().transpose()*end.topLeftCorner<3,3>()).angle();
      std::cout<<frame<<','<<method.first<<','<<method.second<<','<<scan->size()<<','<<selected.selected->size()<<','
        <<ndt.hasConverged()<<','<<delta<<','<<angle*180/M_PI<<','<<ndt.fixed(*scan,end).native<<','
        <<selected.selection_ms<<','<<selected.query_ms<<','<<dt<<'\n';
    }
  }
  return 0;
}
}
