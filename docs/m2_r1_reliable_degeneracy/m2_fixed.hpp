#pragma once

namespace m2 {

class AuditMatcher : public r2::Matcher {
public:
  explicit AuditMatcher(const Cloud::ConstPtr& target,float resolution):r2::Matcher(target) {
    if(resolution==1.f)return;
    setResolution(resolution);
    setInputTarget(target);
    const double c1=10.*(1.-outlier_ratio_),c2=outlier_ratio_/std::pow(resolution,3);
    gauss_d3_=-std::log(c2);
    gauss_d1_=-std::log(c1+c2)-gauss_d3_;
    gauss_d2_=-2.*std::log((-std::log(c1*std::exp(-.5)+c2)-gauss_d3_)/gauss_d1_);
  }

  Mat6 exact(const Cloud& scan,const Pose& pose) const {
    Cloud moved;
    pcl::transformPointCloud(scan,moved,pose);
    std::vector<TargetGridLeafConstPtr> leaves;
    leaves.reserve(7);
    Mat6 result=Mat6::Zero();
    const Mat3 R=pose.topLeftCorner<3,3>().cast<double>();
    for(std::size_t i=0;i<scan.size();++i) {
      target_cells_.getNeighborhoodAtPoint7(moved[i],leaves);
      Eigen::Vector3d first=Eigen::Vector3d::Zero();
      Mat3 second=Mat3::Zero();
      for(const auto* leaf:leaves) {
        const Eigen::Vector3f e=(moved[i].getVector3fMap().cast<double>()-leaf->getMean()).cast<float>();
        const Eigen::Matrix3f Q=leaf->getInverseCov().cast<float>();
        const Eigen::Vector3f q=Q*e;
        const float b=gauss_d2_;
        const float w=b*std::exp(-.5f*b*e.dot(q));
        if(!(w>=0.f&&w<=1.f))continue;
        const double k=-gauss_d1_*w;
        const Eigen::Vector3d gradient=q.cast<double>();
        first+=k*gradient;
        second+=k*(Q.cast<double>()-b*gradient*gradient.transpose());
      }
      const Eigen::Vector3d p=scan[i].getVector3fMap().cast<double>();
      Mat3 cross;
      cross<<0.,-p.z(),p.y(),p.z(),0.,-p.x(),-p.y(),p.x(),0.;
      Eigen::Matrix<double,3,6> J;
      J<<R,-R*cross/5.;
      result.noalias()+=J.transpose()*second*J;
      const Eigen::Vector3d q=R.transpose()*first;
      result.bottomRightCorner<3,3>()+=(.5*(p*q.transpose()+q*p.transpose())-p.dot(q)*Mat3::Identity())/25.;
    }
    return result/double(scan.size());
  }
};

inline void synthetic(const fs::path& out) {
  std::ofstream file(out/"m2_synthetic.csv");
  file<<"case,state,joint,t,r,t_axis_angle_deg,projector_frobenius,expected_pass\n";
  auto make=[](const Mat6& matrix){
    Information information;
    for(int i=0;i<1024;++i) information.add(i,matrix,1.);
    return evaluate(information);
  };
  Mat6 H=Mat6::Identity()*10.;
  const auto normal=make(H);
  file<<"well_conditioned,"<<name(normal.state)<<','<<normal.global.dim<<','<<normal.translation.dim<<','<<normal.rotation.dim
      <<",0,0,"<<int(normal.state==State::NORMAL)<<'\n';
  H(0,0)=.1;
  const auto single=make(H);
  file<<"single_null_like,"<<name(single.state)<<','<<single.global.dim<<','<<single.translation.dim<<','<<single.rotation.dim
      <<",0,0,"<<int(single.state==State::DEGENERATE&&single.translation.dim==1)<<'\n';
  H(1,1)=.10001;
  const auto a=make(H);
  H(0,0)=.10001;H(1,1)=.1;
  const auto b=make(H);
  const double angle=std::acos(std::abs(a.translation.vectors.col(0).dot(b.translation.vectors.col(0))))*deg;
  const double distance=(a.translation.projection-b.translation.projection).norm();
  file<<"two_close_modes,"<<name(b.state)<<','<<b.global.dim<<','<<b.translation.dim<<','<<b.rotation.dim
      <<','<<angle<<','<<distance<<','<<int(b.translation.dim==2&&distance<1e-9&&angle>89.)<<'\n';
  H.setZero();
  const auto unavailable=make(H);
  file<<"zero_information,"<<name(unavailable.state)<<','<<unavailable.global.dim<<','<<unavailable.translation.dim<<','<<unavailable.rotation.dim
      <<",0,0,"<<int(unavailable.state==State::UNCERTAIN&&!unavailable.translation.valid)<<'\n';
  // Coupled null of [x, roll]: marginal projectors each expose a conditional
  // freedom; the joint dimension must not add those marginal dimensions.
  H=Mat6::Identity()*10.; H(0,3)=10.;H(3,0)=10.;
  const auto coupled=make(H);
  file<<"coupled_null,"<<name(coupled.state)<<','<<coupled.global.dim<<','<<coupled.translation.dim<<','<<coupled.rotation.dim
      <<",0,0,"<<int(coupled.global.dim==1&&coupled.translation.dim==1&&coupled.rotation.dim==1)<<'\n';
}

inline int fixed(const fs::path& fixture,const fs::path& out) {
  fs::create_directories(out);
  Observation log(out,false,"",false);
  synthetic(out);
  std::ifstream input(fixture);
  std::ofstream compare(out/"m2_fixed_models.csv");
  compare<<std::setprecision(13)<<"fixture,frame,map,voxel,stage,exact_eigen,exact_translation_eigen,exact_t_axis,exact_psd_gap,psd_joint_eigen,psd_t_eigen,psd_r_eigen,legacy_fine_count,legacy_fine_axis,legacy_fine_eigen,legacy_fine_ratio,legacy_fine_ms\n";
  std::string id,map_name,path,tile,scan_path,stage,loaded,fine_loaded;
  int i=0,frame;
  float resolution;
  std::unique_ptr<AuditMatcher> solver;
  std::unique_ptr<t3::FineMap> fine;
  while(input>>id>>frame>>map_name>>resolution>>stage>>path>>tile>>scan_path) {
    const Pose p=readPose(input);
    const std::string key=path+std::to_string(resolution);
    if(key!=loaded) {
      solver=std::make_unique<AuditMatcher>(load(path),resolution);
      loaded=key;
    }
    if(tile!=fine_loaded) {
      if(tile=="NONE")fine.reset();
      else fine=std::make_unique<t3::FineMap>(tile);
      fine_loaded=tile;
    }
    const auto raw=load(scan_path);
    const auto scan=downsample(raw);
    const auto started=Clock::now();
    const auto points=solver->moments(*scan,p);
    const double ms=1000*elapsed(started);
    log.write(i,0,"FIXED",p,points,nullptr,scan->size(),false,ms,0.);
    const auto proxy=evaluate(summarize(points));
    const auto exact=solver->exact(*scan,p);
    const auto exact_cond=t10::spectrum(exact);
    Eigen::SelfAdjointEigenSolver<Mat6> exact_eig((exact+exact.transpose())*.5);
    Eigen::Vector3d axis=Eigen::Vector3d::Zero();
    if(exact_cond.valid)axis=p.topLeftCorner<3,3>().cast<double>()*exact_cond.axis;
    const auto ft=Clock::now();
    t3::FineStats fs;
    if(fine&&resolution==1.){
      const auto detail=t3::voxel(raw,.20);
      fs=t3::geometry(*detail,p,fine->pairs(*detail,p));
    }
    compare<<id<<','<<frame<<','<<map_name<<','<<resolution<<','<<stage<<',';
    list(compare,exact_eig.eigenvalues()); compare<<',';list(compare,exact_cond.eigen);compare<<',';
    list(compare,axis);compare<<','<<(exact-proxy.mean).norm()<<',';
    list(compare,proxy.global.values);compare<<',';list(compare,proxy.translation.values);compare<<',';
    list(compare,proxy.rotation.values);compare<<','<<fs.count<<',';
    list(compare,fs.axis);compare<<',';list(compare,fs.eigen);compare<<','<<fs.ratio<<','
           <<(fine?1000*elapsed(ft):0.)<<'\n';
    ++i;
  }
  need(input.eof()&&i>0,"invalid M2 fixtures");
  return 0;
}

} // namespace m2
