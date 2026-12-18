#include "seed.cpp"
#include <cassert>
#include <iostream>
#include <filesystem>
int main(int argc,char**){
 bool on=argc==2;
 if(on)setenv("PEAK_SEED","1",1);else unsetenv("PEAK_SEED");
 std::vector<float> p;
 for(int i=0;i<18;i++)for(int j=0;j<18;j++)for(int k=0;k<6;k++)
  for(float x:{i*.15f,j*.15f,k*.15f})p.push_back(x+.05f);
 int n=p.size()/3;
 std::filesystem::create_directories("../../run/unit");
 build8(p.data(),n,3,true,"../../run/unit");
 Matrix4f a=Matrix4f::Identity(),b,c;
 a(0,3)=on?1.f:0.f;
 Matrix4f old=a;
 auto r=align8(p.data(),n,3,a.data(),b.data());
 assert(a==old);
 if(!on)check8();
 else{
  auto d=correlate(p.data(),n,3,a);
  assert(d.accepted&&d.best==origin-5);
  old(0,3)=0;
  Scores h[2]={};
  std::vector<float> row(width*field.nx,1.f);
  std::vector<const float*> q(250,row.data());
  for(auto &s:h)s[origin+2]=2;
  assert(choose(h,q).accepted);
  q.pop_back();assert(!choose(h,q).accepted);q.push_back(row.data());
  h[1][origin+6]=3;assert(!choose(h,q).accepted);
  h[1][origin+6]=0;
  for(auto &s:h)s[origin-4]=2;
  assert(!choose(h,q).accepted);
  for(auto &s:h)s[0]=3;
  assert(!choose(h,q).accepted);
  for(auto &s:h)s[origin-1]=4;
  assert(!choose(h,q).accepted);
 }
 auto ref=alignRef(p.data(),n,3,old.data(),c.data());
 assert(b==c&&r.hits==ref.hits&&r.hits>=250&&r.it==ref.it);
 std::cout<<"on="<<on<<" hits="<<r.hits<<" x="<<b(0,3)<<"\n";
}
