#pragma once

#include <pcl/filters/voxel_grid.h>

namespace normal_regression {

Cloud::Ptr loadPc(const std::filesystem::path& path,int fields) {
  std::ifstream stream(path,std::ios::binary);
  std::string line;
  size_t count=0;
  while(std::getline(stream,line)){
    if(line.rfind("POINTS ",0)==0) count=std::stoull(line.substr(7));
    if(line=="DATA binary") break;
  }
  if(line!="DATA binary" || count==0) throw std::runtime_error("Invalid IILABS PCD "+path.string());
  auto out=Cloud::Ptr(new Cloud);
  out->reserve(count);
  for(size_t i=0;i<count;++i) {
    float p[4]{};
    read(stream,p,fields);
    if(!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
    Point q;q.x=p[0];q.y=p[1];q.z=p[2];q.intensity=p[3];
    out->push_back(q);
  }
  for(char pad;stream.get(pad);) if(pad!=0) throw std::runtime_error("Unexpected IILABS PCD padding");
  return out;
}

std::shared_ptr<const bievr::BIEVRMap> prepare(const char* raw,std::ostream& receipt) {
  std::ifstream input(raw,std::ios::binary);
  if(!input) throw std::runtime_error("Missing DIFF-only projected capture");
  bievr::BIEVRMap::Config config;
  config.weighted=config.smooth=true;
  auto map=std::make_shared<bievr::BIEVRMap>(config);
  size_t samples=0,frames=0;
  while(input.peek()!=EOF) {
    uint32_t n;
    read(input,&n);
    bievr::Pointcloud points;
    points.resize(n);
    std::vector<double> ranges(n);
    for(size_t i=0;i<n;++i) {
      double row[4];
      read(input,row,4);
      points[i]=Eigen::Vector3d(row[0],row[1],row[2]);
      ranges[i]=row[3];
    }
    map->integratePoints(points,&ranges);
    ++frames;
    samples+=n;
  }
  if(frames!=1513 || samples!=28533658) throw std::runtime_error("Unexpected DIFF-only map population");
  receipt<<"frames,projected_returns,total_voxels\n"<<frames<<','<<samples<<','<<map->size()<<'\n';
  return map;
}

void window(const std::filesystem::path& dir,const std::filesystem::path& out,Cloud::ConstPtr target,
            std::shared_ptr<const bievr::BIEVRMap> map,Native& native) {
  std::ifstream anchor(dir/"anchor.tsv"),imu(dir/"imu.tsv"),scans(dir/"scans.tsv");
  V3 pos;float yaw,x,y,z,w;
  if(!(anchor>>pos.x()>>pos.y()>>pos.z()>>yaw>>x>>y>>z>>w))
    throw std::runtime_error("No frozen normal evaluation anchor");
  const Eigen::Quaternionf q=Eigen::Quaternionf(w,x,y,z).normalized();
  std::ofstream output(out);
  output<<std::setprecision(17)<<"arm,stamp_ns,x,y,z,qx,qy,qz,qw,input,selected,replaced,corrections,core_ms,select_ms,match_ms,m2,h_attempt,h_result,h_reason,h_screen_ms,h_validate_ms,h_innovation,h_nis,h_end_m2,h_seed_hits,h_end_hits,h_m1_selected,k_rank,k_support,k_split,k_e0,k_e1,k_e2,k_e3,k_e4,k_e5,k_update,k_info_ms,k_projection_ms,ordered_matches,frontend_pack_ms,m2_initial_ms,m2_terminal_ms,convert_ms,predict_ms\n";
  const bool m7=std::getenv("M7_ONLY_J") != nullptr;
  Matcher mh('R',target,map,native,nullptr),mj(m7?'J':'R',target,map,native,nullptr);
  mj.h_m1=true;
  Registration::Ptr rh(&mh,[](Registration*){}),rj(&mj,[](Registration*){});
  Tracker h(rh,pos,q,0.),j(rj,pos,q,0.);
  recovery::History h_history,j_history;
  std::ofstream events_h(out.string()+".R_events"),events_j(out.string()+".S_events");
  events_h<<"frame,stamp_ns,trigger,outcome,past,slots,modes,single_ms,past_ms,refine_ms,guard_ms,total_ms\n";
  events_j<<"frame,stamp_ns,trigger,outcome,past,slots,modes,single_ms,past_ms,refine_ms,guard_ms,total_ms\n";
  mh.recovery_log=&events_h;
  mj.recovery_log=&events_j;
  Imu sample;
  auto next=[&]()->bool{
    return bool(imu>>sample.t>>sample.acc.x()>>sample.acc.y()>>sample.acc.z()
                            >>sample.gyro.x()>>sample.gyro.y()>>sample.gyro.z());
  };
  bool available=next();
  std::string filename;
  Stamp stamp;
  while(scans>>stamp>>filename) {
    const auto started=Clock::now();
    const auto source=loadPc(dir/filename,4);
    Cloud::Ptr base(new Cloud);
    pcl::VoxelGrid<Point> filter;
    filter.setLeafSize(.1,.1,.1);
    filter.setInputCloud(source);
    filter.filter(*base);
    bievr::Pointcloud cloud;
    cloud.resize(base->size());
    for(size_t i=0;i<base->size();++i) cloud[i]=(*base)[i].getVector3fMap().cast<double>();
    std::vector<Imu> batch;
    while(available&&sample.t<=stamp) {
      batch.push_back(sample);
      available=next();
    }
    const double common=elapsedMs(started);
    const auto apply=[&](char arm,Tracker& tracker,Matcher& matcher){
      const auto begin=Clock::now();
      for(const auto& item:batch) tracker.predict(rosTime(item.t),item.acc,item.gyro);
      const double predict_ms=elapsedMs(begin);
      auto& memory=arm=='R'?h_history:j_history;
      auto& registration=arm=='R'?rh:rj;
      matcher.high=cloud;
      matcher.scan_stamp=stamp;
      matcher.recovery_velocity=tracker.vel();
      if(!m7)matcher.past=memory.propagate(batch,stamp);
      tracker.decision_hook=[&](const Pose& prediction,Pose& matched){return mapAdmission(tracker,matcher,prediction,matched);};
      matcher.h_pred_cov=tracker.covariance();
      const auto before=tracker.map_updates;
      tracker.correct(rosTime(stamp),base);
      if(!m7){
        if(matcher.stats.h_attempt!="F")memory.anchors.clear();
        else if(tracker.map_updates>before)memory.keep(std::move(matcher.recovery_points),tracker,registration,stamp);
      }
      const auto p=tracker.pos();
      const auto q=tracker.quat();
      const auto& s=matcher.stats;
      output<<arm<<','<<stamp<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()
            <<','<<s.input<<','<<s.selected<<','<<s.replaces_final<<','<<tracker.map_updates-before<<','
            <<elapsedMs(begin)+common<<','<<s.select_ms<<','<<s.match_ms<<','<<s.m2<<','<<s.h_attempt<<','
            <<s.h_result<<','<<s.h_reason<<','<<s.h_screen_ms<<','<<s.h_validate_ms<<','<<s.h_innovation<<','<<s.h_nis<<','<<s.h_end_m2<<','<<s.h_seed_hits<<','
            <<s.h_end_hits<<','<<s.h_m1_selected<<','<<s.k_space.rank<<','<<s.k_space.support<<','<<s.k_space.split_noise;
      for(int i=0;i<6;++i) output<<','<<s.k_space.eigen(i);
      output<<','<<s.k_update<<','<<s.k_info_ms<<','<<s.k_project_ms<<','<<s.ordered_matches<<','<<s.frontend_pack_ms<<','
            <<s.m2_initial_ms<<','<<s.m2_terminal_ms<<','<<common<<','<<predict_ms<<'\n';
    };
    if(m7)apply('J',j,mj);
    else{apply('R',h,mh);apply('S',j,mj);}
  }
}
}
