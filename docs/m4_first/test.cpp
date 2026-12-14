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
 if(on)setenv("GUIDE_FIRST","1",1);else unsetenv("GUIDE_FIRST");
 std::vector<float> p;
 for(int i=0;i<12;i++)for(int j=0;j<12;j++)for(int k=0;k<6;k++)
  for(float x:{i*.15f,j*.15f,k*.15f})p.push_back(x+.05f);
 int n=p.size()/3;
 float a[16]={1,0,0,0,0,1,0,0,0,0,1,0,.09f,.02f,0,1},b[16],c[16];
 std::filesystem::create_directories("../../run/unit/ref");
 build8(p.data(),n,3,true,"../../run/unit");
 buildRef(p.data(),n,3,true,"../../run/unit/ref");
 auto m=align8(p.data(),n,3,a,b);
 auto old=alignRef(p.data(),n,3,a,c);
 assert(m.hits>=250&&m.it<=35&&m.fine>0);
 if(!on){
  assert(m.it==old.it&&m.hits==old.hits&&m.end==old.end);
  for(int i=0;i<16;i++)assert(b[i]==c[i]);
 }else{
  a[12]=100;
  auto z=align8(p.data(),n,3,a,b);
  assert(!z.hits&&!z.it);
  for(int i=0;i<16;i++)assert(b[i]==a[i]);
 }
 std::cout<<"enabled="<<on<<" hits="<<m.hits<<" fine="<<m.fine<<" trials="<<m.it<<"\n";
}
