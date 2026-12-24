from pathlib import Path
a=Path('../../run/author')
b=Path('../../run/build');b.mkdir(exist_ok=True)
src=(a/'src/laserMapping.cpp').read_text().splitlines(True)
def lines(lo,hi):return ''.join(src[lo-1:hi])
body=lines(1,58)+lines(61,137)+lines(139,140)+lines(164,276)+lines(406,453)+lines(607,710)
body=body.replace('#include <Python.h>','#include <iomanip>')
body+='''
extern "C" void start_rt(){
 ros::Time::init();
 NUM_MAX_ITERATIONS=3;filter_size_surf_min=filter_size_map_min=.5; cube_len=1000;DET_RANGE=100;fov_deg=180;
 gyr_cov=acc_cov=.1;b_gyr_cov=b_acc_cov=.0001;
 extrinR={1,0,0,0,1,0,0,0,1};
'''+lines(749,776)+'''
}
extern "C" int step_rt(double begin, int n,float *inpts,int ni,double* u,double* report,float* out){
 Measures.lidar_beg_time=begin;
 Measures.imu.clear();Measures.lidar->clear();
 for(int j=0;j<n;j++){
  PointType p{};p.x=inpts[5*j];p.y=inpts[5*j+1];p.z=inpts[5*j+2];p.intensity=inpts[5*j+3];p.curvature=inpts[5*j+4];
  Measures.lidar->push_back(p);
 }
 lidar_end_time=begin+Measures.lidar->back().curvature/1000.;
 for(int j=0;j<ni;j++,u+=7){
  sensor_msgs::ImuPtr msg(new sensor_msgs::Imu);msg->header.stamp.fromSec(u[0]);
  msg->angular_velocity.x=u[1];msg->angular_velocity.y=u[2];msg->angular_velocity.z=u[3];
  msg->linear_acceleration.x=u[4];msg->linear_acceleration.y=u[5];msg->linear_acceleration.z=u[6];Measures.imu.push_back(msg);
 }
 if(!ni)return -1;
'''+lines(828,882).replace('continue;','return 0;')+lines(886,916)+lines(919,922)+'''
 Eigen::Map<Eigen::Matrix<double,4,4,Eigen::RowMajor>> m(report);
 m.setIdentity(); m.block<3,3>(0,0)=state_point.rot.toRotationMatrix();m.block<3,1>(0,3)=state_point.pos;
 report[16]=feats_down_size;report[17]=effct_feat_num;report[18]=ikdtree.size();
 for(int j=0;j<int(feats_undistort->size());++j){
   PointType p{};RGBpointBodyToWorld(&feats_undistort->points[j],&p);
   out[3*j]=p.x;out[3*j+1]=p.y;out[3*j+2]=p.z;
 }
 return feats_undistort->size();
}
'''
(b/'core.cpp').write_text(body)
imu=(a/'src/IMU_Processing.hpp').read_text().replace('double last_lidar_end_time_;','double last_lidar_end_time_=0;').replace('V3D acc_s_last;','V3D acc_s_last=Zero3d;')
(b/'IMU_Processing.hpp').write_text(imu)
(b/'fast_lio').mkdir(exist_ok=True)
(b/'fast_lio/Pose6D.h').write_text('#include <fast_lio_localization/Pose6D.h>\nnamespace fast_lio {using Pose6D=fast_lio_localization::Pose6D;}\n')
