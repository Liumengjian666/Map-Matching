#include "hold.cpp"
void initSeed(const float*,int,int,const char*);
void guide(const float*,int,int,const float*,float*);
int main(){
 for(int n:{0,200,1024,1025,1307,2048,2049,3000,22170,101231}){
  auto a=heldIndices(n);
  std::vector<int> kept(n,1),rest;
  int k=std::min(1024,n);
  for(int i=0;i<k;i++)kept[(2LL*i+1)*n/(2*k)]=0;
  for(int i=0;i<n;i++)if(kept[i])rest.push_back(i);
  assert(a.size()==std::min(size_t(1024),rest.size()));
  for(size_t i=0;i<a.size();i++)assert(a[i]==rest[(2*i+1)*rest.size()/(2*a.size())]);
 }
 TestLoss z;z.common=249;z.allA=z.sharedA=1;assert(!z.pass());
 z.common++;assert(z.pass());z.sharedB=1;assert(!z.pass());
 std::vector<float> p;
 for(int i=0;i<36;i++)for(int j=0;j<20;j++)for(int k=0;k<10;k++)
  for(float x:{i*.15f,j*.15f,k*.15f})p.push_back(x+.05f);
 int n=p.size()/3;
 Matrix4f x=Matrix4f::Identity(),y;
 x(0,3)=1.f;
 unsetenv("PEAK_SEED");
 initSeed(p.data(),n,3,"../../run/unit");guide(p.data(),n,3,x.data(),y.data());assert(x==y);
 setenv("PEAK_SEED","1",1);
 initSeed(p.data(),n,3,"../../run/unit");
 auto ids=heldIndices(n);
 for(int i=0;i<2;i++){
  checkLayer();auto a=scoreLayer(p.data(),3,ids,T::Identity(),x.cast<double>());
  std::vector<float> pool;
  for(int id:ids)pool.insert(pool.end(),p.begin()+id*3,p.begin()+id*3+3);
  assert(fabs(eval8(pool.data(),ids.size(),3,T::Identity()).cost-a.allA)<1e-8);
  assert(fabs(eval8(pool.data(),ids.size(),3,x.cast<double>()).cost-a.allB)<1e-8);
  swapLayer();
 }
 assert(!validateSeed(true,p.data(),n,3,x.data(),x.data()));
 assert(!validateSeed(false,p.data(),n,3,x.data(),x.data()));
 guide(p.data(),n,3,x.data(),y.data());
 std::cout<<"grid result "<<y(0,3)<<" "<<y(1,3)<<std::endl; record.flush();
 assert(x(0,3)==1.f&&fabs(y(0,3)-.2)<1e-6&&y(1,3)==0);
 Matrix4f target=Matrix4f::Identity();assert(validateSeed(true,p.data(),n,3,x.data(),target.data()));
 std::cout<<"disjoint, boundary, full loss, fallback and positive seed OK\n";
}
