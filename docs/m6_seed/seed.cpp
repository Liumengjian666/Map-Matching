#include "bridge.h"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <vector>
#include <omp.h>
void buildRef(const float*,int,int,bool,const char*);
Receipt alignRef(const float*,int,int,const float*,float*);
namespace {
using namespace Eigen;
using V=Vector3d;
using Key=std::array<int,3>;
Key key(const V&p){return {int(floor(p.x())),int(floor(p.y())),int(floor(p.z()))};}
V readp(const float*p){return Map<const Vector3f>(p).cast<double>();}
#include "field.inc"
constexpr int origin=width*radius+radius;
bool enabled;
std::ofstream logSeed;
int uniquePeak(const Scores& scores){
 int i=std::max_element(scores.begin(),scores.end())-scores.begin();
 return strictPeak(scores,i)&&std::count(scores.begin(),scores.end(),scores[i])==1?i:-1;
}
bool closeTo(int a,int b){
 return a>=0&&b>=0&&abs(a/width-b/width)<=1&&abs(a%width-b%width)<=1;
}
struct Decision{
 int best=-1,left=-1,right=-1,common=0;
 double center=0,score=0;
 bool accepted=false;
};
Decision choose(const Scores (&half)[2],const std::vector<const float*>& ptr){
 Scores sum{};
 for(int i=0;i<width*width;i++)sum[i]=half[0][i]+half[1][i];
 Decision d;
 int i=d.best=uniquePeak(sum);
 d.left=uniquePeak(half[0]);d.right=uniquePeak(half[1]);
 d.center=sum[origin];d.score=*std::max_element(sum.begin(),sum.end());
 if(i<0)return d;
 for(auto q:ptr)if(q&&field.at(q,i)&&field.at(q,origin))d.common++;
 int x=i%width-radius,y=i/width-radius;
 d.accepted=x*x+y*y>1&&closeTo(d.left,i)&&closeTo(d.right,i)&&
   half[0][i]>half[0][origin]&&half[1][i]>half[1][origin]&&d.common>=250;
 return d;
}
Decision correlate(const float*p,int n,int stride,const Matrix4f& guess){
 Matrix4d t=guess.cast<double>();
 int K=std::min(n,1024);
 Scores half[2]={};
 std::vector<const float*> ptr(K);
 for(int j=0;j<K;j++){
  int k=(2LL*j+1)*n/(2*K);
  V x=t.topLeftCorner<3,3>()*readp(p+k*stride)+t.topRightCorner<3,1>();
  auto q=ptr[j]=field.patch(x);
  if(!q)continue;
  for(int y=0;y<width;y++)for(int x=0;x<width;x++)
    half[j&1][y*width+x]+=q[y*field.nx+x];
 }
 return choose(half,ptr);
}
}
void build8(const float*p,int n,int stride,bool split,const char*path){
 buildRef(p,n,stride,split,path);
 enabled=std::getenv("PEAK_SEED")!=nullptr;
 if(!enabled)return;
 field.build(p,n,stride);
 logSeed.open(std::string(path)+"/seed.csv");
 logSeed<<"peak,even,odd,common,center_score,peak_score,guided,dx,dy,tx,ty,tz,probe_ms\n"<<std::setprecision(17);
}
Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 if(!enabled)return alignRef(p,n,stride,guess,out);
 double start=omp_get_wtime();
 Matrix4f local=Map<const Matrix4f>(guess);
 Decision d=correlate(p,n,stride,local);
 V shift=V::Zero();
 if(d.accepted){
  shift=shiftPeak(d.best);
  local.topRightCorner<3,1>()+=shift.cast<float>();
 }
 double ms=1000*(omp_get_wtime()-start);
 auto result=alignRef(p,n,stride,local.data(),out);
 logSeed<<d.best<<','<<d.left<<','<<d.right<<','<<d.common<<','<<d.center<<','<<d.score<<','<<d.accepted<<','<<shift.x()<<','<<shift.y()<<','<<local(0,3)<<','<<local(1,3)<<','<<local(2,3)<<','<<ms<<'\n';
 return result;
}
