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
  output<<std::setprecision(17)<<"arm,stamp_ns,x,y,z,qx,qy,qz,qw,input,selected,replaced,corrections,core_ms,select_ms,match_ms\n";
  Matcher ma('A',target,map,native,nullptr),mg('G',target,map,native,nullptr);
  Registration::Ptr ra(&ma,[](Registration*){}),rg(&mg,[](Registration*){});
  Tracker a(ra,pos,q,0.),g(rg,pos,q,0.);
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
      matcher.high=cloud;
      tracker.decision_hook=[&](const Pose&,Pose&){return matcher.observations;};
      const auto before=tracker.map_updates;
      tracker.correct(rosTime(stamp),base);
      const auto p=tracker.pos();
      const auto q=tracker.quat();
      const auto& s=matcher.stats;
      output<<arm<<','<<stamp<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()
            <<','<<s.input<<','<<s.selected<<','<<s.replaces_final<<','<<tracker.map_updates-before<<','
            <<elapsedMs(begin)+common<<','<<s.select_ms<<','<<s.match_ms<<'\n';
    };
    apply('A',a,ma);
    apply('G',g,mg);
  }
}
}
