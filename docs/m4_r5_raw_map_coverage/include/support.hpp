#pragma once
#include "observed_optimizer.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <unordered_map>

namespace exclusive {
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix3d;
using Grid=pclomp::VoxelGridCovariance<pcl::PointXYZI>;
using Leaf=Grid::Leaf;
using Cloud=pcl::PointCloud<pcl::PointXYZI>;
using Pose=bievr::Transform;
using Clock=std::chrono::steady_clock;
inline double ms(Clock::time_point t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}

struct Geometry {
  std::vector<Eigen::Vector3f> reps;
  Vec values=Vec::Zero(),normal=Vec::Zero(),mean=Vec::Zero();
  Mat raw=Mat::Zero();
  bool plane=false;
};

inline bool fine(const bievr::BIEVRMap& map,const Vec& w){
  auto key=map.hashIndex(w);
  const auto* voxel=map.getVoxel(key);
  if(!voxel&&map.nearestVoxel(w,key))voxel=map.getVoxel(key);
  if(!voxel)return false;
  const Vec local=voxel->T_C_W_*w;
  double h=0,u=0,v=0;
  return bievr::sampleValueAndGradient(voxel,local.x()*map.inv_px_size,local.y()*map.inv_px_size,h,u,v);
}

struct CoarseHit {
  size_t leaves=0,planes=0,distance_ok=0,covered=0;
  const Geometry* surf=nullptr;
  double plane_distance=0,real_distance=0;
};

class Support {
 public:
  Support(Grid& grid,const Cloud& map,const std::string& folder):grid(grid),out(folder+"/coarse_fine.csv"),
      points(folder+"/support_points.csv"),index(folder+"/index.csv"),reasons(folder+"/pointwise_map_reason.csv"){
    const auto start=Clock::now();
    for(auto p:map){
      const auto* leaf=grid.getLeaf(p);
      if(!leaf)throw std::runtime_error("Frozen representative has no native leaf");
      groups[leaf].reps.emplace_back(p.x,p.y,p.z);
    }
    size_t planar=0,represented=0,invalid=0;
    double max_mean=0.;
    for(auto& [leaf,h]:groups){
      if(leaf->nr_points<6){++invalid;continue;}
      if(int(h.reps.size())!=leaf->nr_points)throw std::runtime_error("Native representative count mismatch");
      h.mean=leaf->mean_;
      Vec recomputed=Vec::Zero();
      for(const auto& p:h.reps){
        const Vec w=p.cast<double>();
        recomputed+=w;
        const Vec d=w-h.mean;
        h.raw.noalias()+=d*d.transpose();
      }
      const auto n=double(h.reps.size());
      h.raw*=(n-1)/(n*n);
      max_mean=std::max(max_mean,(recomputed/n-h.mean).norm());
      const Eigen::SelfAdjointEigenSolver<Mat> ev(h.raw);
      if(ev.info()!=Eigen::Success||!ev.eigenvalues().allFinite())continue;
      h.values=ev.eigenvalues().cwiseMax(0.);
      h.normal=ev.eigenvectors().col(0);
      h.plane=h.values[2]>0&&h.values[1]>0&&h.values[1]>=2*h.values[0];
      planar+=h.plane;
      represented+=h.reps.size();
    }
    if(max_mean>1e-8)throw std::runtime_error("Native world-frame grid lookup mismatch");
    index<<"cloud_points,grid_leaves,below_native_min_or_bad,planar_leaves,valid_leaf_representatives,max_mean_delta_m,build_ms\n";
    index<<map.size()<<','<<groups.size()<<','<<invalid<<','<<planar<<','<<represented<<','<<max_mean<<','<<ms(start)<<'\n';
    out<<std::setprecision(15)<<"frame,stamp,pose,input,f_only,c_only,both,neither,fine,coarse,c_only_ratio_fine,no_coarse_leaf,no_planar_leaf,normal_distance_fail,coverage_fail,fine_ms,coarse_ms,point_to_plane_eig0,point_to_plane_eig1,point_to_plane_eig2,c_raw_6d_eig0,c_raw_6d_eig1,c_raw_6d_eig2,c_raw_6d_eig3,c_raw_6d_eig4,c_raw_6d_eig5,seed_x,seed_y,seed_z\n";
    points<<std::setprecision(10)<<"frame,point_index,class,x,y,z,leaf_x,leaf_y,leaf_z,nx,ny,nz,raw_l0,raw_l1,raw_l2,native_floor,normal_distance,rep_distance,rep_count,c00,c01,c02,c11,c12,c22\n";
    reasons<<"frame,point_index,class,direct7_leaf_count,planar_leaf_count,normal_gate_count,finite_footprint_count,rejection_stage\n";
    if(!out||!points||!index||!reasons)throw std::runtime_error("Cannot open support audit");
  }

  CoarseHit query(const Vec& w,std::vector<Grid::LeafConstPtr>& leaves) const {
    pcl::PointXYZI point;
    point.x=w.x();point.y=w.y();point.z=w.z();
    grid.getNeighborhoodAtPoint7(point,leaves);
    CoarseHit hit;
    hit.leaves=leaves.size();
    double best=.30*.30;
    for(const auto* leaf:leaves){
      const auto it=groups.find(leaf);
      if(it==groups.end())throw std::runtime_error("Unbacked native leaf");
      const auto& h=it->second;
      if(!h.plane)continue;
      ++hit.planes;
      const double residual=std::abs(h.normal.dot(w-h.mean));
      if(residual>std::min(.10,2.*std::sqrt(h.values[0])))continue;
      ++hit.distance_ok;
      double nearest=INFINITY;
      for(const auto& p:h.reps)nearest=std::min(nearest,(p.cast<double>()-w).squaredNorm());
      if(nearest>.30*.30)continue;
      ++hit.covered;
      if(hit.surf&&nearest==best){
        const Vec a=h.mean.array().floor().matrix(),b=hit.surf->mean.array().floor().matrix();
        if(!std::lexicographical_compare(a.data(),a.data()+3,b.data(),b.data()+3))continue;
      }else if(nearest>best)continue;
      best=nearest;
      hit.surf=&h;
      hit.real_distance=std::sqrt(nearest);
      hit.plane_distance=residual;
    }
    return hit;
  }

  void write(size_t frame,uint64_t stamp,const char* pose_tag,const Pose& pose,const bievr::BIEVRMap& map,
             const bievr::Pointcloud& id,bool save_points){
    size_t count[4]={},reject[4]={};
    double f_ms=0.,c_ms=0.;
    Mat normal_info=Mat::Zero();
    bievr::Matrix66 h6=bievr::Matrix66::Zero();
    std::vector<Grid::LeafConstPtr> leaves;
    for(size_t i=0;i<id.size();++i){
      const Vec w=pose*id[i];
      const auto fs=Clock::now();
      const bool f=fine(map,w);
      f_ms+=ms(fs);
      const auto cs=Clock::now();
      const auto c=query(w,leaves);
      c_ms+=ms(cs);
      const auto cls=(f?1:0)+(c.surf?2:0);
      ++count[cls];
      if(!f&&!c.surf)++reject[!c.leaves?0:(!c.planes?1:(!c.distance_ok?2:3))];
      if(save_points){
        const char* reason=c.surf?"COARSE_VALID":(!c.leaves?"NO_DIRECT7_LEAF":(!c.planes?"NO_QUALIFYING_PLANE":(!c.distance_ok?"NORMAL_DISTANCE_FAIL":(!c.covered?"FINITE_FOOTPRINT_FAIL":"NO_SELECTED_LEAF"))));
        reasons<<frame<<','<<i<<','<<cls<<','<<c.leaves<<','<<c.planes<<','<<c.distance_ok<<','<<c.covered<<','<<reason<<'\n';
      }
      if(cls==2){
        auto& h=*c.surf;
        const Vec body_n=pose.linear().transpose()*h.normal;
        bievr::Vector6 j;
        j<<id[i].cross(body_n)/5.,body_n;
        h6.noalias()+=j*j.transpose();
        normal_info.noalias()+=h.normal*h.normal.transpose();
      }
      if(save_points){
        points<<frame<<','<<i<<','<<cls<<','<<w.x()<<','<<w.y()<<','<<w.z();
        if(c.surf){
          const auto& h=*c.surf;
          points<<','<<h.mean.x()<<','<<h.mean.y()<<','<<h.mean.z()<<','<<h.normal.x()<<','<<h.normal.y()<<','<<h.normal.z()
                <<','<<h.values.x()<<','<<h.values.y()<<','<<h.values.z()<<','<<.01*h.values.z()
                <<','<<c.plane_distance<<','<<c.real_distance<<','<<h.reps.size();
          for(int r=0;r<3;++r)for(int col=r;col<3;++col)points<<','<<h.raw(r,col);
        }else for(int empty=0;empty<19;++empty)points<<',';
        points<<'\n';
      }
    }
    out<<frame<<','<<stamp<<','<<pose_tag<<','<<id.size()<<','<<count[1]<<','<<count[2]<<','<<count[3]<<','<<count[0]
       <<','<<count[1]+count[3]<<','<<count[2]+count[3]<<','<<double(count[2])/std::max(size_t(1),count[1]+count[3]);
    for(auto n:reject)out<<','<<n;
    out<<','<<f_ms<<','<<c_ms;
    const auto spectrum3=Eigen::SelfAdjointEigenSolver<Mat>(normal_info,Eigen::EigenvaluesOnly).eigenvalues().eval();
    for(int i=0;i<3;++i)out<<','<<spectrum3[i];
    const auto spectrum6=Eigen::SelfAdjointEigenSolver<bievr::Matrix66>(h6,Eigen::EigenvaluesOnly).eigenvalues().eval();
    for(int i=0;i<6;++i)out<<','<<spectrum6[i];
    out<<','<<pose.translation().x()<<','<<pose.translation().y()<<','<<pose.translation().z()<<'\n';
  }
 private:
  Grid& grid;
  std::unordered_map<const Leaf*,Geometry> groups;
  std::ofstream out,points,index,reasons;
};

} // namespace exclusive
