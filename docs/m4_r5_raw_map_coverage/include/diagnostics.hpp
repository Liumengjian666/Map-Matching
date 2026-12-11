#pragma once
#include <cstdlib>
#include <random>

namespace closure {

const std::set<size_t> shield_frames{30,75,120,2524,2548,2605};
constexpr double nan=std::numeric_limits<double>::quiet_NaN();

struct Samples {
  bievr::Pointcloud points;
  size_t coarse=0, fine=0;
};

Samples choose(const bievr::BIEVRMap& map,const LocalPose& seed,const bievr::Pointcloud& high,
               char method,size_t budget,size_t frame,double leaf) {
  Samples selected;
  if(method=='F'){
    bievr::Pointcloud coarse,fine;
    bievr::sampleInformed(map,seed,high,coarse,fine,.1,300);
    return {fine+coarse,coarse.size(),fine.size()};
  }
  if(method=='S'){
    bievr::voxelDownsample(high,selected.points,leaf);
    selected.coarse=selected.points.size();
    return selected;
  }
  if(method!='R') return {high,0,high.size()};
  if(!budget || budget>high.size()) {
    // Independent state-dependent deskew can change the number of available source points.
    if(!budget) throw std::runtime_error("Random sampler requires an ID budget");
    budget=high.size();
  }
  std::mt19937 random(7u+static_cast<unsigned>(frame));
  selected.points.resize(budget);
  size_t needed=budget;
  for(size_t i=0;i<high.size()&&needed;++i){
    if(std::uniform_int_distribution<size_t>(0,high.size()-i-1)(random)<needed){
      selected.points[budget-needed]=high[i];
      --needed;
    }
  }
  selected.coarse=budget;
  return selected;
}

struct Rating {
  size_t voxels=0,valid=0;
  double loss=0,weak=0,strong=0,flat_weak=0,rotation=0;
  double lookup_ms=0, stencil_ms=0;
  bievr::Matrix66 info=bievr::Matrix66::Zero();
};

Rating rating(const bievr::BIEVRMap& map,const LocalPose& pose,const bievr::Pointcloud& points,
              const Eigen::Vector3d& axis,const Eigen::Vector3d& m2_axis,
              std::ostream* details=nullptr,const std::string& site="",size_t frame=0,char method='E') {
  Rating result;
  const bool plane=method=='P', tangent=method!='I'&&!plane;
  for(size_t i=0;i<points.size();++i) {
    const bievr::Point p=points[i], w=pose*p;
    const auto lookup=Clock::now();
    size_t key=map.hashIndex(w);
    const auto* voxel=map.getVoxel(key);
    if(!voxel&&map.nearestVoxel(w,key)) voxel=map.getVoxel(key);
    result.lookup_ms+=elapsedMs(lookup);
    if(!voxel) continue;
    ++result.voxels;
    const Eigen::Vector3d c=voxel->T_C_W_*w;
    const double u=c.x()*map.inv_px_size,v=c.y()*map.inv_px_size;
    double h=0,du=0,dv=0;
    const auto stencil=Clock::now();
    const bool valid=plane || bievr::sampleValueAndGradient(voxel,u,v,h,du,dv);
    result.stencil_ms+=elapsedMs(stencil);
    if(!valid) continue;
    ++result.valid;
    const Eigen::Matrix3d C=voxel->T_C_W_.linear();
    const Eigen::Vector3d normal=C.transpose().col(2);
    const Eigen::Vector3d full=C.transpose()*Eigen::Vector3d(-map.inv_px_size*du,-map.inv_px_size*dv,1);
    const Eigen::Vector3d gradient=tangent?full:normal;
    const double r=c.z()-h, abs_r=std::abs(r), weight=abs_r<=.1?1.:.1/abs_r;
    result.loss+=abs_r<=.1?.5*r*r:.1*(abs_r-.05);
    const double d=gradient.dot(axis), flat=normal.dot(axis);
    const bool known=axis.allFinite();
    const Eigen::RowVector3d source_gradient=gradient.transpose()*pose.linear();
    bievr::Row6 j;
    j<<-source_gradient*bievr::skew(p)/5.,source_gradient;
    result.info.noalias()+=weight*j.transpose()*j;
    result.rotation+=weight*j.head<3>().squaredNorm();
    if(known){
      result.weak+=weight*d*d;
      result.strong+=weight*std::max(0.,gradient.squaredNorm()-d*d);
      result.flat_weak+=weight*flat*flat;
    }
    if(details) *details<<site<<','<<frame<<','<<i<<','<<key<<','<<w.x()<<','<<w.y()<<','<<w.z()<<','
      <<u<<','<<v<<','<<voxel->mean_img_dist_<<','<<du*map.inv_px_size<<','<<dv*map.inv_px_size<<','
      <<gradient.x()<<','<<gradient.y()<<','<<gradient.z()<<','<<r<<','<<weight<<','<<d<<','<<flat<<','
      <<gradient.dot(m2_axis)<<','<<normal.dot(m2_axis)<<'\n';
  }
  if(!axis.allFinite()) result.weak=result.strong=result.flat_weak=nan;
  return result;
}

void setup(std::ostream& fixed,std::ostream& details) {
  fixed<<std::setprecision(16)<<"site,frame,stamp_ns,arm,input,selected,id_budget,coarse,fine,"
    "seed_voxel_hits,seed_valid,terminal_voxel_hits,terminal_valid,last_LM_valid,select_ms,match_ms,seed_lookup_diagnostic_ms,seed_stencil_diagnostic_ms,"
    "seed_loss_sum,terminal_loss_sum,seed_weak,seed_strong,seed_flat_weak,terminal_weak,terminal_strong,terminal_flat_weak,"
    "seed_rotation,terminal_rotation,ID_unique_map_queries,ID_direct_lookup_diagnostic_ms,m2,m2_dim,m2_x,m2_y,m2_z,eval_axis_x,eval_axis_y,eval_axis_z,"
    "seed_x,seed_y,seed_z,x,y,z,rotation_rad";
  for(const char* prefix:{"seed","terminal"})
    for(int i=0;i<6;++i) for(int j=i;j<6;++j) fixed<<','<<prefix<<"_H"<<i<<j;
  fixed<<'\n';
  details<<std::setprecision(12)<<"site,frame,point,voxel,x,y,z,u_px,v_px,mid_m,h_u,h_v,g_x,g_y,g_z,residual_m,weight,g_axis,g_axis_plane,g_m2,g_m2_plane\n";
}

void probe(const std::string& site,size_t frame,Stamp stamp,const bievr::Pointcloud& high,
           const Pose& guess,const bievr::BIEVRMap& map,Native& native,double leaf,
           std::ostream& fixed,std::ostream& details) {
  Stats m2;
  native.inspect(cloudOf(high),guess,guess,m2);
  Eigen::Vector3d m2_axis=Eigen::Vector3d::Constant(nan);
  if(m2.weak_dim==1&&m2.weak.norm()>.5) m2_axis=m2.weak.cast<double>().normalized();
  const Eigen::Vector3d axis=site=="Shield1"?Eigen::Vector3d(.975002,.22058,-.0267369).normalized():m2_axis;
  const LocalPose seed(guess.cast<double>());
  std::vector<size_t> direct_keys;
  direct_keys.reserve(high.size());
  for(size_t i=0;i<high.size();++i) direct_keys.push_back(map.hashIndex(seed*high[i]));
  std::sort(direct_keys.begin(),direct_keys.end());
  direct_keys.erase(std::unique(direct_keys.begin(),direct_keys.end()),direct_keys.end());
  std::vector<const bievr::Voxel*> found(direct_keys.size());
  const auto start_lookup=Clock::now();
  for(size_t i=0;i<direct_keys.size();++i) found[i]=map.getVoxel(direct_keys[i]);
  const double direct_query_ms=elapsedMs(start_lookup);
  size_t budget=0;
  for(char arm:std::string("FERSPI")){
    const auto start=Clock::now();
    const auto selected=choose(map,seed,high,arm,budget,frame,leaf);
    const double select_ms=elapsedMs(start);
    if(arm=='F') budget=selected.points.size();
    bievr::RegistrationConfig config;
    if(arm=='P') config.img_residual=config.img_jacobian=false;
    if(arm=='I') config.img_jacobian=false;
    const auto match=Clock::now();
    bievr::LsqRegistration solve(map,selected.points,config);
    const auto fit=solve.computeTransformation(seed);
    const double match_ms=elapsedMs(match);
    const auto initial=rating(map,seed,selected.points,axis,m2_axis,arm=='E'?&details:nullptr,site,frame,arm);
    const auto terminal=rating(map,fit,selected.points,axis,m2_axis,nullptr,site,frame,arm);
    fixed<<site<<','<<frame<<','<<stamp<<','<<arm<<','<<high.size()<<','<<selected.points.size()<<','<<budget<<','
         <<selected.coarse<<','<<selected.fine<<','<<initial.voxels<<','<<initial.valid<<','<<terminal.voxels<<','<<terminal.valid<<','
         <<solve.numEffectivePoints()<<','<<select_ms<<','<<match_ms<<','<<initial.lookup_ms<<','<<initial.stencil_ms<<','
         <<initial.loss<<','<<terminal.loss<<','<<initial.weak<<','<<initial.strong<<','<<initial.flat_weak<<','
         <<terminal.weak<<','<<terminal.strong<<','<<terminal.flat_weak<<','<<initial.rotation<<','<<terminal.rotation<<','
         <<(arm=='F'?direct_keys.size():0)<<','<<(arm=='F'?direct_query_ms:0.)<<','
         <<m2.m2<<','<<m2.weak_dim<<','<<m2_axis.transpose().format(Eigen::IOFormat(12,0,","))<<','
         <<axis.transpose().format(Eigen::IOFormat(12,0,","))<<','
         <<seed.translation().transpose().format(Eigen::IOFormat(16,0,","))<<','
         <<fit.translation().transpose().format(Eigen::IOFormat(16,0,","))<<','
         <<Eigen::AngleAxisd(seed.linear().transpose()*fit.linear()).angle();
    for(const auto* info:{&initial.info,&terminal.info})
      for(int i=0;i<6;++i) for(int j=i;j<6;++j) fixed<<','<<(*info)(i,j);
    fixed<<'\n';
  }
}

}  // namespace closure
