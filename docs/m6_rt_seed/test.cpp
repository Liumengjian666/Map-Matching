#include "guide.cpp"
#include <cassert>
#include <iostream>
namespace dense {
#include "field.inc"
}
int main(){
 std::vector<float> map;
 for(int x=-30;x<31;x++)for(int y=-20;y<21;y++)for(int z=-2;z<=1;z++)
  if((x*x+3*y-z)%7==0)for(auto a:{x,y,z})map.push_back(.2*a+.001);
 field.build(map.data(),map.size()/3,3);dense::field.build(map.data(),map.size()/3,3);
 size_t count=0;
 for(int x=-45;x<=45;x++)for(int y=-38;y<=38;y++)for(int z=-5;z<=5;z++){
  V v(.2*x,.2*y,.2*z);
  float a[529]={};field.patch(v,a);
  auto q=dense::field.patch(v);
  for(int i=0;i<529;i++){assert(a[i]==(q?dense::field.at(q,i):0));count++;}
 }
 Matrix4f m=Matrix4f::Identity(),o;
 guide(map.data(),map.size()/3,3,m.data(),o.data());assert(m==o);
 std::cout<<"identical values "<<count<<" disabled identical\n";
}
