#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <unordered_set>
#include <stdexcept>
#include <tuple>

#include <bievr_lio/ls_optimizer.h>
#include <bievr_lio/preprocess.h>
#include <bievr_lio/utils.h>
#include <pcl/common/transforms.h>
#include <pclomp/ndt_omp.h>
#include <tbb/global_control.h>
#include "m2.hpp"

using Clock = std::chrono::steady_clock;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Pose = Eigen::Matrix4f;
using Key = std::array<int,3>;
using Tuple = std::array<double,4>;
constexpr uint64_t freeze = 1706671529700000000ULL;
constexpr uint64_t origin = 1706671289699506000ULL;
const std::array<int,10> sample_seconds{275,300,325,350,375,400,425,450,475,500};

template<class T> void read(std::istream& input, T* data, std::size_t count) {
  if (!input.read(reinterpret_cast<char*>(data), sizeof(T)*count))
    throw std::runtime_error("Truncated capture");
}

struct Frame {
  uint64_t stamp = 0;
  uint32_t stage = 0;
  bievr::Transform pose = bievr::Transform::Identity();
  bievr::Pointcloud points;
  std::vector<double> ranges;
};

bool next(std::istream& input, Frame& f) {
  if (input.peek() == EOF) return false;
  uint32_t count;
  read(input,&f.stamp,1);
  read(input,&f.stage,1);
  read(input,&count,1);
  if (count>300000 || f.stage>1) throw std::runtime_error("Invalid capture");
  Eigen::Matrix4d p;
  read(input,p.data(),16);
  f.pose = bievr::Transform(p);
  std::vector<Tuple> records(count);
  read(input,records.data(),count);
  f.points.resize(count);
  f.ranges.resize(count);
  for (uint32_t i=0; i<count; ++i) {
    f.points[i] = Eigen::Map<const Eigen::Vector3d>(records[i].data());
    f.ranges[i] = records[i][3];
  }
  return true;
}

Key cell(const Eigen::Vector3d& p, double leaf) {
  const Eigen::Array3i k=(p.array()/leaf).floor().cast<int>();
  return {k[0],k[1],k[2]};
}

Cloud::Ptr asCloud(const bievr::Pointcloud& p) {
  Cloud::Ptr cloud(new Cloud);
  cloud->reserve(p.size());
  for (size_t i=0;i<p.size();++i) cloud->push_back(pcl::PointXYZ(p[i].x(),p[i].y(),p[i].z()));
  return cloud;
}

double ms(Clock::time_point t) {
  return std::chrono::duration<double,std::milli>(Clock::now()-t).count();
}

class Direct7 : public pclomp::NormalDistributionsTransform<pcl::PointXYZ,pcl::PointXYZ> {
 public:
  m2::Information info(const Cloud& src, const Pose& pose) {
    return query(src,pose,true).second;
  }
  double score(const Cloud& src, const Pose& pose) { return query(src,pose,false).first; }

 private:
  std::pair<double,m2::Information> query(const Cloud& src,const Pose& pose,bool information) {
    double reward=0;
    m2::Information out;
    std::vector<TargetGridLeafConstPtr> neighbors;
    Cloud moved;
    pcl::transformPointCloud(src,moved,pose);
    const Eigen::Matrix3d R=pose.topLeftCorner<3,3>().cast<double>();
    for (size_t i=0; i<src.size(); ++i) {
      target_cells_.getNeighborhoodAtPoint7(moved[i],neighbors);
      Eigen::Matrix3d C=Eigen::Matrix3d::Zero();
      double point_reward=0;
      for (const auto* leaf:neighbors) {
        const Eigen::Vector3f e=(moved[i].getVector3fMap().cast<double>()-leaf->getMean()).cast<float>();
        const Eigen::Matrix3f M=leaf->getInverseCov().cast<float>();
        const float b=gauss_d2_;
        const float x=std::exp(-.5f*b*e.dot(M*e));
        if (!(b*x>=0 && b*x<=1)) continue;
        point_reward-=gauss_d1_*x;
        if (information) C.noalias()+=double(-gauss_d1_*b*x)*M.cast<double>();
      }
      reward+=point_reward;
      if (information) {
        const Eigen::Vector3d p=src[i].getVector3fMap().cast<double>();
        Eigen::Matrix<double,3,6> J;
        J << R,-R*bievr::skew(p)/5.;
        out.add(i,J.transpose()*C*J,point_reward);
      }
    }
    return {reward/std::max<size_t>(src.size(),1),out};
  }
};

struct Observation {
  const bievr::Voxel* voxel=nullptr;
  double plane=0,height=0,dx=0,dy=0;
  bievr::Row6 normal,full;
};

bool observe(const bievr::BIEVRMap& map,const bievr::Transform& pose,
             const bievr::Point& source,Observation& out) {
  const auto world=pose*source;
  size_t hash=map.hashIndex(world);
  auto* voxel=map.getVoxel(hash);
  if (!voxel && map.nearestVoxel(world,hash)) voxel=map.getVoxel(hash);
  if (!voxel) return false;
  const auto local=voxel->T_C_W_*world;
  const double f=map.inv_px_size;
  if (!bievr::sampleValueAndGradient(voxel,local.x()*f,local.y()*f,out.height,out.dx,out.dy))
    return false;
  const Eigen::Matrix3d R=voxel->T_C_W_.linear()*pose.linear();
  Eigen::Matrix<double,3,6> J;
  J << -R*bievr::skew(source),R;
  out.voxel=voxel;
  out.plane=local.z();
  out.dx*=f;
  out.dy*=f;
  out.normal=J.row(2);
  out.full=out.normal-out.dx*J.row(0)-out.dy*J.row(1);
  return true;
}

double poseLoss(double r) {
  const double a=std::abs(r);
  return a<=.1 ? .5*r*r : .1*(a-.05);
}

struct PairSums {
  bievr::Matrix66 plane=bievr::Matrix66::Zero(),height=bievr::Matrix66::Zero();
  double normal_axis=0,full_axis=0,both_axis=0,plane_loss=0,height_loss=0;
};

PairSums analyze(const bievr::BIEVRMap& map,const bievr::Transform& pose,
                 const bievr::Pointcloud& pool,const Eigen::Vector3d& axis,
                 std::ostream* points,int seconds) {
  PairSums sums;
  Eigen::Vector3d imu_axis=pose.linear().transpose()*axis;
  for (size_t i=0; i<pool.size(); ++i) {
    Observation o;
    if (!observe(map,pose,pool[i],o)) continue;
    const double r=o.plane-o.height;
    const double w_plane=std::min(1.,.1/std::max(std::abs(o.plane),1.e-12));
    const double w_height=std::min(1.,.1/std::max(std::abs(r),1.e-12));
    sums.plane.noalias()+=w_plane*o.normal.transpose()*o.normal;
    sums.height.noalias()+=w_height*o.full.transpose()*o.full;
    const double a=o.normal.tail<3>().dot(imu_axis),b=o.full.tail<3>().dot(imu_axis);
    sums.normal_axis+=w_plane*a*a;
    sums.full_axis+=w_height*b*b;
    sums.both_axis+=w_height*a*a;
    sums.plane_loss+=poseLoss(o.plane);
    sums.height_loss+=poseLoss(r);
    if (points) {
      const auto p=pose*pool[i];
      *points << seconds << ',' << i << ',' << p.x() << ',' << p.y() << ',' << p.z()
              << ',' << o.voxel->mean_img_dist_ << ',' << o.height << ',' << o.dx << ',' << o.dy
              << ',' << o.plane << ',' << r << ',' << a << ',' << b << '\n';
    }
  }
  return sums;
}

bievr::Pointcloud selectCommon(const bievr::BIEVRMap& map,const bievr::Pointcloud& pool,
                              const std::vector<bievr::Transform>& poses) {
  bievr::Pointcloud common;
  for (size_t i=0; i<pool.size(); ++i) {
    const bool usable=std::all_of(poses.begin(),poses.end(),[&](const auto& pose){
      Observation tmp;
      return observe(map,pose,pool[i],tmp);
    });
    if (usable) common.push_back(pool[i]);
  }
  return common;
}

std::vector<bievr::Transform> candidates(const Frame& frame,const m2::Result& m) {
  std::vector<bievr::Transform> poses{frame.pose};
  if (m.state==m2::State::DEGENERATE && m.translation.valid &&
      !m.translation.ambiguous && m.translation.dim>0) {
    for (int k=0;k<m.translation.dim;++k) {
      const auto u=frame.pose.linear()*m.translation.vectors.col(k);
      for (double step:{-.5,-.25,.25,.5}) {
        auto pose=frame.pose;
        pose.translation()+=u*step;
        poses.push_back(pose);
      }
    }
  }
  return poses;
}

void writePose(std::ostream& stream,const bievr::Transform& pose) {
  const Eigen::Quaterniond q(pose.linear());
  const auto v=pose.translation();
  stream << ',' << v[0] << ',' << v[1] << ',' << v[2]
         << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
}

struct ScanGroups {
  double height[2]{}, weight[2]{};
  uint32_t count[2]{};
};

void repeatability(std::istream& source,const bievr::BIEVRMap& map,const std::string& path) {
  source.clear();
  source.seekg(0);
  std::map<std::tuple<size_t,int,int>,ScanGroups> pixels;
  Frame frame;
  while (next(source,frame)) {
    if (frame.stage || frame.stamp>=freeze) throw std::runtime_error("Repeatability split leakage");
    const size_t group=(frame.stamp/1000000000ULL)%2;
    const auto cloud=frame.pose*frame.points;
    // Fixed subsample before voxel access, applied identically to both disjoint time groups.
    for (size_t i=0;i<cloud.size();i+=5) {
      const bievr::Point point=cloud[i];
      const size_t hash=map.hashIndex(point);
      const auto* voxel=map.getVoxel(hash);
      if (!voxel) continue;
      const auto p=voxel->T_C_W_*point;
      const int u=std::floor(p.x()*map.inv_px_size);
      const int v=std::floor(p.y()*map.inv_px_size);
      if (u<0||v<0||v>=voxel->bump_weights_.rows()||u>=voxel->bump_weights_.cols()) continue;
      auto& x=pixels[{hash,u,v}];
      const auto w=std::min(.5,1./frame.ranges[i]);
      x.height[group]+=w*p.z();
      x.weight[group]+=w;
      ++x.count[group];
    }
  }
  std::ofstream out(path);
  out << "voxel,u,v,mid_m,n_A,n_B,height_A_m,height_B_m,abs_difference_m\n";
  for (const auto& entry:pixels) {
    const auto [hash,u,v]=entry.first;
    const auto& s=entry.second;
    if (s.count[0]<2 || s.count[1]<2) continue;
    const auto* voxel=map.getVoxel(hash);
    const auto a=s.height[0]/s.weight[0],b=s.height[1]/s.weight[1];
    out<<hash<<','<<u<<','<<v<<','<<voxel->mean_img_dist_<<','<<s.count[0]<<','<<s.count[1]
       <<','<<a<<','<<b<<','<<std::abs(a-b)<<'\n';
  }
}

struct VoxelMean {
  Eigen::Vector3d sum=Eigen::Vector3d::Zero();
  size_t count=0;
};

int main(int argc,char** argv) {
  if (argc!=4) return 2;
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism,8);
  std::ifstream mapping(argv[1],std::ios::binary),testing(argv[2],std::ios::binary);
  if (!mapping || !testing) throw std::runtime_error("Missing capture");
  std::string output=argv[3];
  bievr::BIEVRMap::Config config;
  config.max_size=1500000;
  config.weighted=true;
  config.smooth=true;
  bievr::BIEVRMap map(config);
  std::map<Key,VoxelMean> cells;
  Frame f;
  size_t frames=0,returns=0;
  std::unordered_set<size_t> touched;
  uint64_t last=0;
  Eigen::Vector3d first_position;
  while (next(mapping,f)) {
    if (f.stage || f.stamp>=freeze || f.stamp<=last) throw std::runtime_error("Map leakage or bad stamps");
    if (!frames) first_position=f.pose.translation();
    last=f.stamp;
    ++frames;
    returns+=f.points.size();
    auto world=f.pose*f.points;
    map.integratePoints(world,&f.ranges);
    for (size_t i=0;i<world.size();++i) {
      const Eigen::Vector3d p=world[i];
      touched.insert(map.hashIndex(p));
      auto& stat=cells[cell(p,.15)];
      stat.sum+=p;
      ++stat.count;
    }
  }
  if (frames==0) throw std::runtime_error("Empty map");
  const Eigen::Vector3d physical=(f.pose.translation()-first_position).normalized();
  Cloud::Ptr target(new Cloud);
  for (const auto& entry:cells) {
    const Eigen::Vector3d p=entry.second.sum/double(entry.second.count);
    target->push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
  }
  {
    std::ofstream cloud_file(output+"/prior_ndt_15cm.pcd",std::ios::binary);
    cloud_file << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " << target->size() << "\nHEIGHT 1\nPOINTS " << target->size() << "\nDATA binary\n";
    for (const auto& p:*target) {
      const float xyz[3]={p.x,p.y,p.z};
      cloud_file.write(reinterpret_cast<const char*>(xyz),sizeof xyz);
    }
    if (!cloud_file) throw std::runtime_error("Cannot export NDT target");
  }
  std::ofstream map_dump(output+"/prior_bievr_observed.bin",std::ios::binary);
  auto write=[&](const auto* ptr,size_t n) {
    map_dump.write(reinterpret_cast<const char*>(ptr),sizeof(*ptr)*n);
  };
  size_t dumped=0;
  std::vector<size_t> ordered_keys(touched.begin(),touched.end());
  std::sort(ordered_keys.begin(),ordered_keys.end());
  for (size_t key:ordered_keys) {
    const auto* voxel=map.getVoxel(key);
    if (!voxel) continue;
    ++dumped;
    const Eigen::Matrix4d ws=voxel->T_C_W_.matrix();
    const int dims[2]={int(voxel->bump_smoothed_.rows()),int(voxel->bump_smoothed_.cols())};
    write(&key,1); write(ws.data(),16); write(dims,2);
    write(&voxel->mean_img_dist_,1);
    write(voxel->bump_img_.data(),voxel->bump_img_.size());
    write(voxel->bump_smoothed_.data(),voxel->bump_smoothed_.size());
    write(voxel->bump_weights_.data(),voxel->bump_weights_.size());
  }
  if (!map_dump) throw std::runtime_error("Cannot export observed voxel attributes");
  {
    std::ofstream receipt(output+"/map_receipt.csv");
    receipt << "frames,returns,last_stamp_ns,ndt_target_points,bievr_voxels,exported_observed_voxels,axis_x,axis_y,axis_z\n"
            << frames << ',' << returns << ',' << last << ',' << target->size() << ','
            << map.size() << ',' << dumped << ',' << physical.x() << ',' << physical.y() << ',' << physical.z() << '\n';
  }
  Direct7 ndt;
  ndt.setResolution(1.);
  ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
  ndt.setNumThreads(8);
  ndt.setStepSize(.1);
  ndt.setTransformationEpsilon(.01);
  ndt.setMaximumIterations(35);
  ndt.setInputTarget(target);

  std::ofstream result(output+"/fixed_raw.csv"),scores(output+"/scores_raw.csv"),
    structures(output+"/structure_points.csv"),matrices(output+"/information_raw.csv");
  result<<std::setprecision(17)<<"seconds,stamp_ns,arm,input,legal,selected,setup_ms,solve_ms,x,y,z,qx,qy,qz,qw,converged\n";
  scores<<std::setprecision(17)<<"seconds,stamp_ns,slot,arm,support,score,x,y,z,qx,qy,qz,qw\n";
  structures<<"seconds,id,x,y,z,mid,height,grad_x,grad_y,plane_r,height_r,plain_axial,full_axial\n";
  matrices<<"seconds,m2_state,m2_dim,m2_reliability,m2_hits,m2_effective_fraction,m2_spectrum_min,m2_spectrum_max,common,axis_x,axis_y,axis_z,axial_plane,axial_height_normal_only,axial_height_full,m2_axis_x,m2_axis_y,m2_axis_z,m2_axis_angle_deg,model,row,col,value\n";
  size_t slot=0;
  while (slot<sample_seconds.size() && next(testing,f)) {
    if (!f.stage) continue;
    const uint64_t wanted=origin+sample_seconds[slot]*1000000000ULL;
    if (f.stamp<wanted) continue;
    if (f.stamp>wanted+200000000ULL) throw std::runtime_error("Expected pre-registered scan missing");
    int sec=sample_seconds[slot++];
    const auto setup=Clock::now();
    bievr::Pointcloud high,low,fine,coarse;
    bievr::voxelDownsample(f.points,high,.1);
    bievr::sampleInformed(map,f.pose,high,coarse,fine,.1,300);
    const auto mid=fine+coarse;
    const auto cloud=asCloud(high);
    const auto moments=ndt.info(*cloud,f.pose.matrix().cast<float>());
    const auto eig=m2::evaluate(moments);
    const auto hypotheses=candidates(f,eig);
    const auto common=selectCommon(map,high,hypotheses);
    if (common.empty()) continue;
    const auto sums=analyze(map,f.pose,common,physical,&structures,sec);
    const Eigen::Vector3d weak=f.pose.linear()*eig.translation.vectors.col(0);
    const double angle=eig.translation.valid ?
      std::acos(std::clamp(std::abs(weak.dot(physical)),0.,1.))*180./std::acos(-1.) :
      std::numeric_limits<double>::quiet_NaN();
    for (auto model:{0,1})
      for (int r=0;r<6;++r) for (int c=0;c<6;++c)
        matrices << sec << ',' << m2::name(eig.state) << ',' << eig.translation.dim << ','
                 << eig.translation.reliability << ',' << moments.hits << ',' << moments.fraction() << ','
                 << eig.translation.values[0] << ',' << eig.translation.values[2] << ',' << common.size() << ',' << physical.x() << ','
                 << physical.y() << ',' << physical.z() << ',' << sums.normal_axis << ','
                 << sums.both_axis << ',' << sums.full_axis << ','
                 << weak.x() << ',' << weak.y() << ',' << weak.z() << ',' << angle << ',' << model << ',' << r << ',' << c
                 << ',' << (model?sums.height:sums.plane)(r,c) << '\n';
    // One source representative per spatial voxel and exact common budget with MID.
    low=high;
    double fine_leaf=.1,coarse_leaf=2.;
    for (int i=0;i<14;++i) {
      double leaf=(fine_leaf+coarse_leaf)/2.;
      bievr::Pointcloud trial;
      bievr::voxelDownsample(high,trial,leaf);
      if (trial.size()>=mid.size()) {
        low=std::move(trial);
        fine_leaf=leaf;
      } else {
        coarse_leaf=leaf;
      }
    }
    bievr::Pointcloud voxel_balanced;
    for (size_t i=0;i<mid.size();++i) voxel_balanced.push_back(low[i*low.size()/mid.size()]);
    const auto sparse=asCloud(voxel_balanced);
    const auto informed=asCloud(mid);
    const auto seed=f.pose.matrix().cast<float>().eval();
    const double setup_ms=ms(setup);
    for (size_t i=0;i<hypotheses.size();++i) {
      const auto& h=hypotheses[i];
      const auto sub=analyze(map,h,common,physical,nullptr,sec);
      auto emit=[&](const char* arm,size_t count,double value){
        scores << sec << ',' << f.stamp << ',' << i << ',' << arm << ',' << count << ',' << value;
        writePose(scores,h);
        scores << '\n';
      };
      emit("NDT",cloud->size(),ndt.score(*cloud,h.matrix().cast<float>()));
      emit("VOXEL_NDT",sparse->size(),ndt.score(*sparse,h.matrix().cast<float>()));
      emit("MID_NDT",informed->size(),ndt.score(*informed,h.matrix().cast<float>()));
      emit("PLANE",common.size(),-sub.plane_loss/common.size());
      emit("HEIGHT",common.size(),-sub.height_loss/common.size());
    }
    for (const auto& arm:std::vector<std::pair<std::string,Cloud::Ptr>>{{"NDT",cloud},{"VOXEL_NDT",sparse},{"MID_NDT",informed}}) {
      const auto begin=Clock::now();
      ndt.setInputSource(arm.second);
      Cloud aligned;
      ndt.align(aligned,seed);
      result<<sec<<','<<f.stamp<<','<<arm.first<<','<<high.size()<<','<<common.size()<<','
            <<arm.second->size()<<','<<setup_ms<<','<<ms(begin);
      writePose(result,bievr::Transform(ndt.getFinalTransformation().cast<double>()));
      result<<','<<ndt.hasConverged()<<'\n';
    }
    for (auto type:{0,1,2}) {
      bievr::RegistrationConfig cfg;
      cfg.img_residual=type!=0;
      cfg.img_jacobian=type==2;
      bievr::LsqRegistration solve(map,common,cfg);
      const auto begin=Clock::now();
      auto pose=solve.computeTransformation(f.pose);
      result<<sec<<','<<f.stamp<<','<<(type==0?"PLANE":type==1?"HEIGHT_NO_TANGENT":"HEIGHT")<<','
            <<high.size()<<','<<common.size()<<','<<solve.numEffectivePoints()<<','<<setup_ms<<','<<ms(begin);
      writePose(result,pose);
      result<<",\n";
    }
    result<<sec<<','<<f.stamp<<",SEED,"<<high.size()<<','<<common.size()<<",0,"<<setup_ms<<",0";
    writePose(result,f.pose);
    result<<",\n";
  }
  if (slot!=sample_seconds.size()) throw std::runtime_error("Incomplete return capture");
  repeatability(mapping,map,output+"/repeatability_raw.csv");
}
