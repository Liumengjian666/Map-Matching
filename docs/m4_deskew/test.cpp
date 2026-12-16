#include "motion.hpp"
#include <cassert>
#include <iostream>
int main(){
 using namespace rt63;
 Vec p(3,-1,2),v(20,0,0),w(0,0,1),z=Vec::Zero();
 for(double t:{-.05,0.,.05}){
  Motion a{z,z},b{v,z},c{v,w};
  assert(a.apply(p,t)==p);
  assert((b.apply(p-t*v,t)-p).norm()<1e-12);
  Vec pt=p-t*v;
  Vec raw(cos(t)*pt.x()+sin(t)*pt.y(),-sin(t)*pt.x()+cos(t)*pt.y(),pt.z());
  assert((c.apply(raw,t)-p).norm()<1e-12);
 }
 std::cout<<"static translation rotation and signed time PASS\n";
}
