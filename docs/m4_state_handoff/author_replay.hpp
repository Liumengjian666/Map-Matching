#pragma once
#include <cstdlib>
#include <iomanip>
#include <map>
#include "frozen_map.hpp"

namespace handoff {
constexpr uint64_t freeze = 1706671529700000000ULL;
constexpr uint64_t fork_stamp = 1706671544699671788ULL;
constexpr uint64_t stop = fork_stamp + 20000000000ULL;

struct Replay {
  std::shared_ptr<bievr::BIEVRMap> map;
  std::map<uint64_t, bievr::Transform> outbound;
  std::ofstream trace, history, snapshot;
  Replay(const char* raster, const char* centroids, const char* capture, const std::string& out)
      : map(loadBump(raster, centroids)), trace(out+"/W1.csv"), history(out+"/author_motion.csv"),
        snapshot(out+"/handoff.txt") {
    std::ifstream input(capture,std::ios::binary);
    if(!input || !trace || !history || !snapshot) throw std::runtime_error("Cannot open author replay files");
    while (input.peek()!=EOF) {
      uint64_t stamp;
      uint32_t stage, n;
      Eigen::Matrix4d pose;
      read(input,&stamp); read(input,&stage); read(input,&n); read(input,pose.data(),16);
      if (stamp>=freeze || stage || n>300000 || !outbound.emplace(stamp,bievr::Transform(pose)).second)
        throw std::runtime_error("Unexpected outbound pose record");
      input.seekg(32ULL*n,std::ios::cur);
    }
    if (outbound.size()!=2400) throw std::runtime_error("Wrong outbound record count");
    trace << "stamp_ns,state_ns,x,y,z,qx,qy,qz,qw,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz,gx,gy,gz,acc_scale,pred_x,pred_y,pred_z,match_x,match_y,match_z,pred_vx,pred_vy,pred_vz,selected,effective,core_ms\n";
    trace<<std::setprecision(17);
    history<<std::setprecision(17);
    snapshot<<std::setprecision(17);
  }
};
inline Replay* replay=nullptr;
}
