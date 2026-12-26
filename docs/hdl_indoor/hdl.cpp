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
#include <map>
#include <array>
void fixed(int i,const C& raw,const C& scan){
 using K=std::array<int,3>;
 auto key=[](const P& p){return K{int(floor(p.z*10.f)),int(floor(p.y*10.f)),int(floor(p.x*10.f))};};
 std::map<K,Eigen::Vector4d> g;uint64_t hash=1469598103934665603ULL;
 for(size_t j=0;j<raw.size();j++){
   K k=key(raw[j]);auto& v=g.try_emplace(k,Eigen::Vector4d::Zero()).first->second;
   v+=raw[j].getVector3fMap().cast<double>().homogeneous();
   hash=(hash^j)*1099511628211ULL;for(auto u:k)hash=(hash^unsigned(u))*1099511628211ULL;
 }
 check(g.size()==scan.size());size_t m=0;double mx=0;
 for(auto& kv:g){auto& a=kv.second;mx=std::max(mx,(scan[m++].getVector3fMap().cast<double>()-a.head<3>()/a[3]).norm());}
 std::cerr<<"FIX "<<i<<" "<<raw.size()<<" "<<scan.size()<<" "<<hash<<" "<<mx<<std::endl;
 check(mx<=.0001);
}
int main(int argc,char**argv){
 check(argc==4);std::string d=std::string(argv[1])+"/";
 auto start=Clock::now();auto map=load(argv[3]);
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
 int N=std::stoi(argv[2]);
 for(int i=0;i<abs(N);i++){
  check(bool(s>>t>>file)&&t>prev);prev=t;
  if(N<0&&i!=0&&i!=(-N)/2&&i!=-N-1)continue;
  auto begin=Clock::now();auto raw=load(d+file);double io=ms(begin);
  auto cloud=filter(raw);double filt=ms(begin)-io;
  if(N<0){fixed(i,*raw,*cloud);continue;}
  ros::Time time;int count=0;
  while(ok&&k<=t){check(k>last);last=k;time.fromNSec(k);est.predict(time,acc,gyr);count++;ok=read();}
  check(last<=t);time.fromNSec(t);Eigen::Matrix4f pred=est.matrix();
  auto m=Clock::now();auto aligned=est.correct(time,cloud);double match=ms(m);
  Eigen::Matrix4f fit=ndt->getFinalTransformation(),post=est.matrix();
  Eigen::Quaternionf q(post.block<3,3>(0,0));double total=ms(begin);
  check(aligned&&aligned->size()==cloud->size()&&post.allFinite()&&fit.allFinite()&&pred.allFinite());
  std::cout<<i<<','<<t<<','<<last<<','<<cloud->size()<<",1,"<<ndt->getFinalNumIteration()<<','<<io<<','<<match<<','<<total;
  for(auto f:{pred,fit,post}) for(int j=0;j<3;j++)std::cout<<','<<f(j,3);
  std::cout<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<ndt->hasConverged()<<','<<raw->size()<<','<<count<<','<<filt<<std::endl;
 }
}
