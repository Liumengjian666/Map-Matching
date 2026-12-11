#pragma once
#include "observed_optimizer.hpp"
#include <Eigen/Eigenvalues>
#include <fstream>
#include <iomanip>
#include <limits>
#include <chrono>
#include <cstring>
#include <string_view>

namespace m2native {

constexpr double missing=std::numeric_limits<double>::quiet_NaN();
constexpr double cos20=.9396926207859084;
using Mat=bievr::Matrix66;
using Pose=bievr::Transform;
using Vec=Eigen::Vector3d;

struct Spectrum {
  Eigen::Matrix<double,6,1> full=Eigen::Matrix<double,6,1>::Constant(missing);
  Vec value=Vec::Constant(missing);
  Eigen::Matrix3d axes=Eigen::Matrix3d::Constant(missing);
  int rank=0,weak=-1;
};

inline Spectrum spectrum(const Mat& H,const Pose& t,size_t count,bool full=false){
  Spectrum s;
  if(!H.allFinite()||!t.matrix().allFinite()||!count)return s;
  Mat D=Mat::Zero();
  D.topLeftCorner<3,3>()=t.linear().transpose()/5.;
  D.bottomRightCorner<3,3>()=t.linear().transpose();
  const Mat world=(D.transpose()*(.5*(H+H.transpose()))*D).eval();
  const double scale=std::max(1.,world.norm()); // conservative Frobenius numerical scale
  const double eps=1e-10*scale;
  if(full){
    Eigen::SelfAdjointEigenSolver<Mat> eig(world,Eigen::EigenvaluesOnly);
    if(eig.info()!=Eigen::Success)return s;
    s.full=eig.eigenvalues();
    if(s.full[0]<-eps)return s;
    s.full=s.full.cwiseMax(0.);
  }
  const Eigen::Matrix3d cross=world.topRightCorner<3,3>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rr(world.topLeftCorner<3,3>());
  if(rr.info()!=Eigen::Success||rr.eigenvalues()[0]<-eps)return s;
  Eigen::Matrix3d reduced=world.bottomRightCorner<3,3>();
  for(int i=0;i<3;++i){
    const Eigen::RowVector3d coupling=rr.eigenvectors().col(i).transpose()*cross;
    if(rr.eigenvalues()[i]>eps){
      reduced.noalias()-=coupling.transpose()*coupling/rr.eigenvalues()[i];
      ++s.rank;
    }else if(coupling.norm()>1e-8*scale)return s;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> tt((.5*(reduced+reduced.transpose())).eval());
  if(tt.info()!=Eigen::Success||tt.eigenvalues()[0]<-eps)return s;
  s.value=tt.eigenvalues().cwiseMax(0.);
  s.axes=tt.eigenvectors();
  if(s.value[2]/count<1e-4)return s;
  s.weak=(s.value.array()<=.10*s.value[2]).count();
  if(s.weak==1&&s.value[1]<2*std::max(s.value[0],eps))s.weak=-1;
  return s;
}

struct Direction {
  Spectrum s;
  const char* state="UNKNOWN";
  double split_agreement=missing;
  bool single() const {return std::string_view(state)=="DEGENERATE_SINGLE";}
};

inline Direction qualify(const bievr::IterationTrace& t,size_t input) {
  Direction q;
  q.s=spectrum(t.H,t.pose,t.count,true);
  if(t.count<250||5*t.count<input)return q;
  if(q.s.weak==0)q.state="NORMAL";
  if(q.s.weak>=2)q.state="DEGENERATE_MULTI";
  if(q.s.weak!=1||t.a_count<100||t.count-t.a_count<100)return q;
  const auto a=spectrum(t.group_a,t.pose,t.a_count);
  const auto b=spectrum(t.H-t.group_a,t.pose,t.count-t.a_count);
  if(a.weak!=1||b.weak!=1)return q;
  const Vec d=q.s.axes.col(0),x=a.axes.col(0),y=b.axes.col(0);
  q.split_agreement=std::min({std::abs(x.dot(y)),std::abs(x.dot(d)),std::abs(y.dot(d))});
  if(q.split_agreement>=cos20)q.state="DEGENERATE_SINGLE";
  return q;
}

inline double angular(const Pose& a,const Pose& b){
  if(!a.matrix().allFinite()||!b.matrix().allFinite())return INFINITY;
  return Eigen::AngleAxisd(a.linear().transpose()*b.linear()).angle();
}


inline std::ostream& vector(std::ostream& out,const Vec& p){
  return out<<p.x()<<','<<p.y()<<','<<p.z();
}

struct Previous {
  size_t frame=0;
  uint64_t stamp=0;
  Pose fitted=Pose::Identity();
  Vec axis=Vec::Constant(missing);
  bool valid=false;
};

struct Frame {
  size_t number=0;
  uint64_t stamp=0,proposal_stamp=0;
  size_t proposed_frame=0,input=0;
  Pose seed=Pose::Identity(),fitted=Pose::Identity();
  Direction first,last;
  Vec proposed=Vec::Constant(missing);
  bool offer=false,committed=false,last_at_end=false,save=false;
};

class Session {
 public:
  explicit Session(const std::string& name):frames(name+".directions.csv"),raw(name+".linearizations.csv"){
    frames<<std::setprecision(17)<<"frame,stamp,input,updates,first_state,last_state,proposal,source_frame,source_stamp,"
      "proposal_x,proposal_y,proposal_z,valid_pair,angle_deg,false_proxy,last_at_end,";
    for(auto tag:{"first","last"}){
      frames<<tag<<"_effective,"<<tag<<"_weak_dim,"<<tag<<"_rotation_rank,"<<tag<<"_split_cos,";
      for(int i=0;i<6;++i)frames<<tag<<"_H_eig"<<i<<',';
      for(int i=0;i<3;++i)frames<<tag<<"_S_eig"<<i<<',';
      frames<<tag<<"_axis_x,"<<tag<<"_axis_y,"<<tag<<"_axis_z,";
      for(int i=0;i<3;++i)for(int j=i;j<3;++j)frames<<tag<<"_P"<<i<<j<<',';
    }
    frames<<"iters,export_ms\n";
    raw<<std::setprecision(17)<<"frame,stamp,iter,updates,selected,effective,group_a,nearest,no_chart,out_of_pixels,empty_mask,missing_u,missing_v,trials,";
    for(int r=0;r<4;++r)for(int c=0;c<4;++c)raw<<"T"<<r<<c<<',';
    for(int r=0;r<6;++r)for(int c=r;c<6;++c)raw<<"H"<<r<<c<<',';
    for(int r=0;r<6;++r)for(int c=r;c<6;++c)raw<<"A"<<r<<c<<',';
    for(int i=0;i<6;++i)raw<<"b"<<i<<',';
    raw<<"pose_is_final\n";
    if(!frames||!raw)throw std::runtime_error("Cannot open M2 trace output");
  }

  void begin(size_t index,uint64_t stamp,const Pose& current){
    frame=Frame();
    frame.number=index;frame.stamp=stamp;frame.seed=current;
    if(previous.valid&&index==previous.frame+1&&stamp>previous.stamp&&stamp-previous.stamp<=200000000ULL&&
        (current.translation()-previous.fitted.translation()).norm()<=.75&&angular(current,previous.fitted)<=.2617993877991494){
      frame.offer=true;frame.proposed=previous.axis;
      frame.proposed_frame=previous.frame;frame.proposal_stamp=previous.stamp;
    }
  }

  void finish(const Pose& fitted,size_t input,bool committed){
    frame.input=input;frame.fitted=fitted;frame.committed=committed;
    previous.valid=false;
    if(!trace.size)return;
    const auto& first=trace.iterations[0];
    const auto& last=trace.iterations[trace.size-1];
    frame.first=qualify(first,input);
    frame.last=trace.size==1?frame.first:qualify(last,input);
    frame.last_at_end=(last.pose.matrix()-fitted.matrix()).cwiseAbs().maxCoeff()==0.;
    if(committed&&frame.last.single()&&(last.pose.translation()-fitted.translation()).norm()<=.10&&
        angular(last.pose,fitted)<=.08726646259971647){
      previous={frame.number,frame.stamp,fitted,frame.last.s.axes.col(0),true};
    }
    frame.save=true;
  }

  void write(){
    if(!frame.save)return;
    using Clock=std::chrono::steady_clock;
    const auto start=Clock::now();
    for(size_t k=0;k<trace.size;++k){
      const auto& t=trace.iterations[k];
      const auto& p=t.support;
      if(p.no_chart+p.out_of_pixels+p.empty_mask+t.count!=frame.input)throw std::runtime_error("Unbalanced support counts");
      raw<<frame.number<<','<<frame.stamp<<','<<k<<','<<frame.committed<<','<<frame.input<<','<<t.count<<','<<t.a_count<<','
         <<p.nearest<<','<<p.no_chart<<','<<p.out_of_pixels<<','<<p.empty_mask<<','<<p.missing_u<<','<<p.missing_v<<',';
      raw.write(t.trials.data(),t.attempts);
      raw<<',';
      for(int r=0;r<4;++r)for(int c=0;c<4;++c)raw<<t.pose.matrix()(r,c)<<',';
      for(const auto* H:{&t.H,&t.group_a}) for(int r=0;r<6;++r)for(int c=r;c<6;++c)raw<<(*H)(r,c)<<',';
      for(int i=0;i<6;++i)raw<<t.b[i]<<',';
      raw<<((t.pose.matrix()-frame.fitted.matrix()).cwiseAbs().maxCoeff()==0.)<<'\n';
    }
    const bool pair=frame.offer&&frame.first.single();
    const double angle=pair?std::acos(std::clamp(std::abs(frame.proposed.dot(frame.first.s.axes.col(0))),0.,1.))*180./std::acos(-1.):missing;
    frames<<frame.number<<','<<frame.stamp<<','<<frame.input<<','<<frame.committed<<','<<frame.first.state<<','
      <<frame.last.state<<','<<frame.offer<<','<<frame.proposed_frame<<','<<frame.proposal_stamp<<',';
    vector(frames,frame.proposed)<<','<<pair<<','<<angle<<','<<(frame.offer&&!frame.first.single())<<','<<frame.last_at_end<<',';
    writeDirection(frame.first,trace.iterations[0].count);
    writeDirection(frame.last,trace.iterations[trace.size-1].count);
    const double ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    frames<<trace.size<<','<<ms<<'\n';
  }

  bievr::MatchTrace trace;
  Frame frame;
 private:
  Previous previous;
  std::ofstream frames,raw;
  void writeDirection(const Direction& d,size_t count){
    frames<<count<<','<<d.s.weak<<','<<d.s.rank<<','<<d.split_agreement<<',';
    for(int i=0;i<6;++i)frames<<d.s.full[i]<<',';
    for(int i=0;i<3;++i)frames<<d.s.value[i]<<',';
    vector(frames,d.s.axes.col(0))<<',';
    Eigen::Matrix3d projector=Eigen::Matrix3d::Constant(missing);
    if(d.s.weak>=0)projector=d.s.axes.leftCols(d.s.weak)*d.s.axes.leftCols(d.s.weak).transpose();
    for(int i=0;i<3;++i)for(int j=i;j<3;++j)frames<<projector(i,j)<<',';
  }
};

inline uint64_t hashPoints(const bievr::Pointcloud& fine,const bievr::Pointcloud& coarse){
  uint64_t h=14695981039346656037ULL;
  for(const auto* set:{&fine,&coarse})for(size_t i=0;i<set->size();++i)for(int j=0;j<3;++j){
    uint64_t bits;
    const double x=(*set)[i][j];
    std::memcpy(&bits,&x,sizeof(bits));
    h=(h^bits)*1099511628211ULL;
  }
  return h;
}

} // namespace m2native
