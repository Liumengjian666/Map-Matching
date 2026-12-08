#include <bievr_lio/bievr_map.h>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

// Pure inspection of recorded original registered point clouds. The frozen
// author BIEVR map is used directly for these local snapshots.
int main(int argc, char** argv) {
  if (argc!=3) return 2;
  bievr::BIEVRMap::Config config;
  config.px_size=.05;
  config.voxel_size=.5;
  config.smooth=true;
  config.weighted=false;
  bievr::BIEVRMap map(config);
  std::ifstream input(argv[1],std::ios::binary);
  if(!input) throw std::runtime_error("missing registered cloud binary");
  std::vector<Eigen::Vector3d> xyz;
  std::uint32_t count;
  while(input.read(reinterpret_cast<char*>(&count),sizeof count)){
    if(!count||count>300000) throw std::runtime_error("bad snapshot length");
    std::vector<float> data(3*count);
    if(!input.read(reinterpret_cast<char*>(data.data()),sizeof(float)*data.size()))
      throw std::runtime_error("truncated snapshot");
    bievr::Pointcloud cloud;
    cloud.resize(count);
    for(std::size_t i=0;i<count;++i){
      cloud[i]=Eigen::Map<const Eigen::Vector3f>(data.data()+3*i).cast<double>();
      xyz.push_back(cloud[i]);
    }
    map.integratePoints(cloud);
  }
  if(xyz.empty()) throw std::runtime_error("no points");
  std::ofstream output(argv[2]);
  output<<"x,y,z,mid_m,supported\n";
  for(const auto& point:xyz){
    const auto* voxel=map.getVoxel(map.hashIndex(point));
    output<<point.x()<<','<<point.y()<<','<<point.z()<<','<<(voxel?voxel->mean_img_dist_:0.)<<','<<(voxel!=nullptr)<<'\n';
  }
  return 0;
}
