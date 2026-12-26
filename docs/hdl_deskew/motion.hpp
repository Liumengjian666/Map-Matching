#pragma once
#include <Eigen/Geometry>
namespace rt63 {
using Vec=Eigen::Vector3d;
struct Motion {
 Vec v,w;
 inline Vec apply(const Vec& p,double dt) const {
  const double rate=w.norm();
  if(rate==0)return p+dt*v;
  return Eigen::AngleAxisd(dt*rate,w/rate)*p+dt*v;
 }
};
}
