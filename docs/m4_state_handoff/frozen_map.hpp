#pragma once
#include <fstream>
#include <unordered_map>
#include <bievr_lio/bievr_map.h>

template<typename T> void read(std::istream& s,T* out,size_t n=1) {
  if (!s.read(reinterpret_cast<char*>(out),sizeof(T)*n)) throw std::runtime_error("Truncated sensor/map input");
}
struct Sum { uint64_t count=0; Eigen::Vector3d xyz=Eigen::Vector3d::Zero(); };

inline std::shared_ptr<bievr::BIEVRMap> loadBump(const std::string& raster,const std::string& centroid) {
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
    voxel.T_C_W_=bievr::Transform(p);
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

