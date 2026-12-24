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
int main(int argc,char**argv){
 check(argc==3);std::string d=std::string(argv[1])+"/";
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
 for(int i=0;i<std::stoi(argv[2]);i++){
  check(bool(s>>t>>file)&&t>prev);prev=t;
  auto begin=Clock::now();auto raw=load(d+file);double io=ms(begin);
  auto cloud=filter(raw);double filt=ms(begin)-io;
  ros::Time time;int count=0;
  while(ok&&k<=t){check(k>last);last=k;time.fromNSec(k);est.predict(time,acc,gyr);count++;ok=read();}
  check(last==t);time.fromNSec(t);Eigen::Matrix4f pred=est.matrix();
  auto m=Clock::now();auto aligned=est.correct(time,cloud);double match=ms(m);
  Eigen::Matrix4f fit=ndt->getFinalTransformation(),post=est.matrix();
  Eigen::Quaternionf q(post.block<3,3>(0,0));double total=ms(begin);
  check(aligned&&aligned->size()==cloud->size()&&post.allFinite()&&fit.allFinite()&&pred.allFinite());
  std::cout<<i<<','<<t<<','<<last<<','<<cloud->size()<<",1,"<<ndt->getFinalNumIteration()<<','<<io<<','<<match<<','<<total;
  for(auto f:{pred,fit,post}) for(int j=0;j<3;j++)std::cout<<','<<f(j,3);
  std::cout<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<ndt->hasConverged()<<','<<raw->size()<<','<<count<<','<<filt<<std::endl;
 }
}
