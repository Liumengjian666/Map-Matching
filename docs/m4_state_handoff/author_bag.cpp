#include <bievr_lio/config_loader.h>
#include <bievr_lio/synchronizer.h>
#include <bievr_ros_common/conversions.h>
#include <livox_ros_driver/CustomMsg.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <tbb/global_control.h>
#include "author_replay.hpp"

int main(int argc, char** argv) {
  if (argc < 7) throw std::runtime_error("MAP CENTROIDS CAPTURE OUTPUT -- <author config flags>");
  srand(1);
  handoff::Replay replay(argv[1],argv[2],argv[3],argv[4]);
  handoff::replay=&replay;
  bievr::Config config;
  std::vector<std::string> args{argv[0]};
  for(int i=6;i<argc;++i) args.emplace_back(argv[i]);
  if (!bievr::loadConfigFromArgs(args,config)) return 2;
  const auto threads=config.max_num_threads>0 ? config.max_num_threads : 8;
  tbb::global_control cap(tbb::global_control::max_allowed_parallelism,threads);
  ros::Time::init();
  auto pipeline=std::make_shared<bievr::Pipeline>(config.pipeline_config);
  bievr::Synchronizer synchronizer(pipeline);
  rosbag::Bag bag(config.topic_config.bag_path,rosbag::bagmode::Read);
  rosbag::View view(bag,rosbag::TopicQuery(std::vector<std::string>{
      config.topic_config.pointcloud_topic,config.topic_config.imu_topic}));
  for(const auto& msg:view) {
    if(msg.getTime().toNSec()>=handoff::stop+300000000ULL) break;
    if(auto s=msg.instantiate<livox_ros_driver::CustomMsg>()) {
      bievr::StampedIntensityPointcloud cloud;
      bievr::msgToPointcloud(*s,config.point_filter_num,cloud);
      synchronizer.addPointcloud(cloud);
    } else if(auto s=msg.instantiate<sensor_msgs::Imu>()) {
      bievr::ImuMeasurement imu;
      bievr::msgToImuMeasurement(*s,imu);
      synchronizer.addImu(imu);
    }
  }
}
