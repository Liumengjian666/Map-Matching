#include "kernel.cpp"
#include "bridge.h"
#include <cassert>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <filesystem>
void buildRef(const float*,int,int,bool,const char*);
Receipt alignRef(const float*,int,int,const float*,float*);
int main(int argc,char**argv){
 bool on=argc==2;
 if(on)setenv("GEOMETRY","1",1);else unsetenv("GEOMETRY");
 std::vector<float> p;
 for(int i=0;i<18;i++)for(int j=0;j<18;j++)for(int k=0;k<6;k++)
  for(float x:{i*.15f,j*.15f,k*.15f})p.push_back(x+.05f);
 int n=p.size()/3;
 float a[16]={1,0,0,0,0,1,0,0,0,0,1,0,.09f,.02f,0,1},b[16],c[16];
 std::filesystem::create_directories("../../run/unit/ref");
 build8(p.data(),n,3,true,"../../run/unit");
 buildRef(p.data(),n,3,true,"../../run/unit/ref");
 if(!on)check8();
 auto m=align8(p.data(),n,3,a,b);
 auto old=alignRef(p.data(),n,3,a,c);
 assert(m.hits>=250&&m.it<=35&&(on?m.fine==0:m.fine>0));
 if(!on){
  assert(m.it==old.it&&m.hits==old.hits&&m.end==old.end);
  for(int i=0;i<16;i++)assert(b[i]==c[i]);
 }else{
  a[12]=100;
  auto z=align8(p.data(),n,3,a,b);
  assert(!z.hits&&!z.it);
  for(int i=0;i<16;i++)assert(b[i]==a[i]);
 }
 H h[2]={H::Identity(),H::Identity()};int count[2]={150,150};double ratio;V d;assert(!direction(h,count,300,d,ratio));for(auto& x:h)x(0,0)=.01;assert(direction(h,count,300,d,ratio)&&fabs(d.x())>.999);count[0]=2;assert(!direction(h,count,300,d,ratio));
 children9.clear();Plane a0{V::Zero(),V::UnitX(),.01};assert(!uniqueLocal(a0,d));for(int k:{-1,1}){V x(.6*k,0,0);children9[key(2*x)]={x,V::UnitX(),.01};}assert(uniqueLocal(a0,d)&&uniqueLocal(a0,-d));
 std::cout<<"enabled="<<on<<" hits="<<m.hits<<" fine="<<m.fine<<" trials="<<m.it<<"\n";
}
