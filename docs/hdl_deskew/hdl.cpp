#include <hdl_localization/pose_estimator.hpp>
#include <pclomp/ndt_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <chrono>
#include <fstream>
#include <iomanip>
using P=pcl::PointXYZI;
using C=pcl::PointCloud<P>;
using Clock=std::chrono::steady_clock;
double ms(Clock::time_point t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}
void check(bool b){if(!b) throw std::runtime_error("input/state contract");}
C::Ptr load(std::string p){C::Ptr x(new C);check(!pcl::io::loadPCDFile<P>(p,*x)&&!x->empty());return x;}
C::Ptr filter(C::Ptr x){
 pcl::VoxelGrid<P> v;v.setLeafSize(.1f,.1f,.1f);v.setInputCloud(x);
 C::Ptr y(new C);v.filter(*y);check(!y->empty());return y;
}
#include <filesystem>
#include <hdl_localization/pose_system.hpp>
#include <hdl_localization/odom_system.hpp>
#include <kkl/alg/unscented_kalman_filter.hpp>
using Cloud=C;using Point=P;namespace fs=std::filesystem;
double elapsed(Clock::time_point t){return ms(t)/1000.;}
void need(bool b,const char*s){if(!b)throw std::runtime_error(s);}
C::Ptr downsample(C::Ptr p){return filter(p);}
#include "deskew.inc"
int main(int argc,char**argv){
 check(argc==4);std::string d=std::string(argv[1])+"/";
 std::ofstream desk(std::string(argv[3])+"/desk.csv");
 desk<<std::setprecision(17)<<"frame,bgx,bgy,bgz,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,stamp,n,age_ns,tmin,tmax,speed,omega,delta_mean,delta_max,front_ms,max_diff_m"<<std::endl;
 std::ifstream gyro(d+"gyro");
 const int n=std::stoi(argv[2]);
 auto start=Clock::now();auto map=filter(load(d+"map.pcd"));
 auto ndt=new pclomp::NormalDistributionsTransform<P,P>();
 pcl::Registration<P,P>::Ptr reg(ndt);
 ndt->setTransformationEpsilon(.01);ndt->setResolution(1.);ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
 ndt->setNumThreads(8);ndt->setInputTarget(map);
 std::cerr<<"target "<<map->size()<<" ms "<<ms(start)<<std::endl;
 std::ifstream a(d+"anchor.tsv"),s(d+"scans.tsv"),u(d+"imu.tsv");
 Eigen::Vector3f pos,acc,gyr;float yaw,x,y,z,w;
 check(bool(a>>pos.x()>>pos.y()>>pos.z()>>yaw>>x>>y>>z>>w));
 hdl_localization::PoseEstimator est(reg,pos,Eigen::Quaternionf(w,x,y,z).normalized(),2.);
 uint64_t t,last=0,k,prev=0;std::string file;
 auto read=[&](){return bool(u>>k>>acc.x()>>acc.y()>>acc.z()>>gyr.x()>>gyr.y()>>gyr.z());};
 bool ok=read();
 std::cout<<std::setprecision(17)<<"frame,stamp,imu,points,valid,iter,load_ms,match_ms,total_ms,px,py,pz,mx,my,mz,x,y,z,qx,qy,qz,qw,converged,raw,imu_count,filter_ms\n";
 for(int i=0;i<std::abs(n);i++){
  check(bool(s>>t>>file)&&t>prev);prev=t;
  bool fixed=n<0;
  if(fixed&&i!=0&&i!=(-n)/2&&i!=-n-1)continue;
  auto begin=Clock::now();auto raw=load(d+file);double io=ms(begin);
  if(fixed){
   Eigen::VectorXf state=Eigen::VectorXf::Zero(16);state[6]=1;
   desk<<i<<",0,0,0,0,0,0,1,0,0,0,0,0,0,";
   auto c=correct63(raw,d+file+".time",state,Eigen::Vector3d::Zero(),desk,t,t,true);
   std::cerr<<"fixed "<<i<<" "<<c->size()<<std::endl;continue;
  }
  ros::Time time;int count=0;
  while(ok&&k<=t){check(k>last);last=k;time.fromNSec(k);est.predict(time,acc,gyr);count++;ok=read();}
  check(last==t);time.fromNSec(t);Eigen::Matrix4f pred=est.matrix();
  auto front=Clock::now();
  uint64_t mid,ts;Eigen::Vector3d w0;check(bool(gyro>>mid>>ts>>w0.x()>>w0.y()>>w0.z())&&mid==t&&ts<=mid);
  const Eigen::VectorXf state=est.ukf->mean;
  check(state.size()==16&&state.allFinite()&&state.segment<3>(3)==est.vel());
  desk<<i;
  for(int j:{13,14,15,3,4,5,6,7,8,9})desk<<','<<state[j];
  desk<<','<<w0.x()<<','<<w0.y()<<','<<w0.z()<<',';
  auto cloud=correct63(raw,d+file+".time",state,w0,desk,t,ts,n==20);double filt=ms(front);
  auto m=Clock::now();auto aligned=est.correct(time,cloud);double match=ms(m);
  Eigen::Matrix4f fit=ndt->getFinalTransformation(),post=est.matrix();
  Eigen::Quaternionf q(post.block<3,3>(0,0));double total=ms(begin);
  check(aligned&&aligned->size()==cloud->size()&&post.allFinite()&&fit.allFinite()&&pred.allFinite());
  std::cout<<i<<','<<t<<','<<last<<','<<cloud->size()<<",1,"<<ndt->getFinalNumIteration()<<','<<io<<','<<match<<','<<total;
  for(auto f:{pred,fit,post}) for(int j=0;j<3;j++)std::cout<<','<<f(j,3);
  std::cout<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<ndt->hasConverged()<<','<<raw->size()<<','<<count<<','<<filt<<std::endl;
 }
}
