#include <filesystem>
#include <iostream>
#include "bridge.h"
#include <Eigen/Dense>
#include <omp.h>
#include <fstream>
#include <iomanip>
#include <map>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <cassert>
namespace {
using namespace Eigen;
using V=Vector3d;using M=Matrix3d;using T=Matrix4d;using H=Matrix<double,6,6>;using W=Matrix<double,6,1>;
using Key=std::array<int,3>;
Key key(const V&p){return {int(floor(p.x())),int(floor(p.y())),int(floor(p.z()))};}
struct Moments{
 int n=0;V s=V::Zero();M q=M::Zero();
 void add(V p){n++;s+=p;q.noalias()+=p*p.transpose();}
};
struct Leaf{
 V mu;M Q;double alpha,h;int n;
};
struct Stat{
 V normal,l;Leaf v;double k;
 bool init(const Moments&a,double h){
  if(a.n<6)return false;
  v.n=a.n;v.h=h;v.mu=a.s/a.n;
  M raw=a.q/a.n-v.mu*v.mu.transpose();
  SelfAdjointEigenSolver<M> eig(raw);
  l=eig.eigenvalues();normal=eig.eigenvectors().col(0);
  k=l.sum()>0?l[0]/l.sum():0;
  V d=(l.array()+1./a.n)*((a.n-1.)/a.n);
  if(!d.allFinite()||d[0]<0||d[2]<=0)return false;
  d=d.cwiseMax(.01*d[2]);
  v.Q=eig.eigenvectors()*d.cwiseInverse().asDiagonal()*eig.eigenvectors().transpose();
  v.alpha=a.n/std::sqrt(d.prod()*std::pow(2*M_PI,3));
  return v.Q.allFinite()&&std::isfinite(v.alpha);
 }
};
struct Cell{Key key;int begin=0,num=0;};
std::vector<Cell> table;
std::vector<Leaf> leaves;
Cell& cell(Key k){
 size_t i=(unsigned(k[0])*73856093u^unsigned(k[1])*19349663u^unsigned(k[2])*83492791u)&(table.size()-1);
 while(table[i].num&&table[i].key!=k)i=(i+1)&(table.size()-1);
 return table[i];
}
V readp(const float*p){return Map<const Vector3f>(p).cast<double>();}
double Vbox;
std::string report;
bool audit=false,legacy=false;
std::ofstream ident,spectra;
struct Plane{V mu,n;double sigma;};
std::map<Key,Plane> parents,children9;
void center9(Stat &v,const M &scatter,Key g,int id,bool active){
 const int n=v.v.n;
 SelfAdjointEigenSolver<M> eig(scatter/n);
 V raw=eig.eigenvalues();
 if(eig.info()!=Success||!raw.allFinite()||raw[2]<=0||raw[0]<-128*std::numeric_limits<double>::epsilon()*std::max(1.,raw[2])){
   std::cerr<<"BLOCKED "<<g[0]<<" "<<g[1]<<" "<<g[2]<<" "<<id<<" "<<n<<" "<<raw.transpose()<<std::endl;
   throw std::runtime_error("illegal spectrum");
 }
 if(raw[1]>=2*raw[0]&&raw[1]-raw[0]>1e-12){
   auto &index=id<0?parents:children9;
   index[id<0?g:key(2*v.v.mu)]={v.v.mu,eig.eigenvectors().col(0),sqrt(std::max(0.,raw[0]))};
 }
 V d=raw.cwiseMax(.01*raw[2]);
 M Q=eig.eigenvectors()*d.cwiseInverse().asDiagonal()*eig.eigenvectors().transpose();
 double alpha=n/std::sqrt(d.prod()*std::pow(2*M_PI,3));
 assert(Q.allFinite()&&std::isfinite(alpha)&&d[0]>0);
 if(active&&audit){
  int k[]={g[0],g[1],g[2],id,n};
  ident.write((char*)k,sizeof k);ident.write((char*)v.v.mu.data(),24);
  V old=(v.l.array()+1./n)*((n-1.)/n);
  old=old.cwiseMax(.01*old[2]);
  double rec[]={double(id),double(n),raw[0],raw[1],raw[2],old[0],old[1],old[2],d[0],d[1],d[2],v.v.Q.norm(),Q.norm(),(Q-v.v.Q).norm(),v.v.alpha,alpha};
  spectra.write((char*)rec,sizeof rec);
 }
 if(!legacy){v.v.Q=Q;v.v.alpha=alpha;}
}
}
void buildBase(const float*p,int n,int stride,bool split,const char*path){
 report=path;audit=getenv("R9_AUDIT");legacy=getenv("R9_LEGACY");
 if(audit){ident.open(report+"/ids",std::ios::binary);spectra.open(report+"/spectra",std::ios::binary);}
 double start=omp_get_wtime();
 std::vector<std::pair<Key,int>> order;order.reserve(n);
 V lo=readp(p),hi=lo;
 for(int i=0;i<n;i++){
  V x=readp(p+i*stride);assert(x.allFinite());
  lo=lo.cwiseMin(x);hi=hi.cwiseMax(x);order.push_back({key(x),i});
 }
 Vbox=(hi-lo).prod();assert(Vbox>0);
 std::sort(order.begin(),order.end());
 size_t nc=1;for(int i=1;i<n;i++)nc+=order[i].first!=order[i-1].first;
 size_t slots=1;while(slots<2*nc)slots*=2;
 table.resize(slots);int legal=0,flat=0,single=0,sparse=0,can=0,children=0;
 long long covered=0,nfine=0;
 double angle=0,offset=0,err=0;
 std::ofstream detail(std::string(path)+"/grid.csv");
 detail<<"x,y,z,n,k,eligible,active,angle_deg,offset_m,l0,l1,l2\n";
 for(int i=0;i<n;){
  int first=i;Key g=order[i].first;Moments a,b[8];
  do{
   V x=readp(p+stride*order[i].second);Key h=key(2*x);
   int id=0;for(int j=0;j<3;j++){int s=h[j]-2*g[j];assert(s==0||s==1);id=2*id+s;}
   a.add(x);b[id].add(x);i++;
  }while(i<n&&order[i].first==g);
  Moments sum;int occ=0;bool ok=true;Stat child[8],u;
  for(int j=0;j<8;j++)if(b[j].n){
    sum.n+=b[j].n;sum.s+=b[j].s;sum.q+=b[j].q;occ++;
    if(!child[j].init(b[j],.5))ok=false;
  }
  assert(a.n==sum.n);
  err=std::max({err,(sum.q-a.q).norm()/(1+a.q.norm()),(sum.s-a.s).norm()/(1+a.s.norm())});
  if(!u.init(a,1))continue;
  legal++;covered+=a.n;
  bool eligible=false;
  if(u.k<=.01)flat++;else if(occ<2)single++;else if(!ok)sparse++;else{eligible=true;can++;}
  M parent=M::Zero(),sub[8];for(auto &v:sub)v.setZero();
  for(int j=first;j<i;j++){
    V x=readp(p+stride*order[j].second),e=x-u.v.mu;parent.noalias()+=e*e.transpose();
    Key h=key(2*x);int id=0;for(int l=0;l<3;l++)id=2*id+h[l]-2*g[l];
    if(b[id].n>=6&&child[id].v.n==b[id].n){e=x-child[id].v.mu;sub[id].noalias()+=e*e.transpose();}
  }
  center9(u,parent,g,-1,!(split&&eligible));
  for(int j=0;j<8;j++)if(b[j].n>=6)center9(child[j],sub[j],g,j,split&&eligible);
  Cell& r=cell(g);assert(!r.num);r.key=g;r.begin=leaves.size();
  double ang=0,off=0;
  if(split&&eligible){
   nfine+=a.n;children+=occ;
   for(int j=0;j<8;j++)if(b[j].n){
    leaves.push_back(child[j].v);
    ang+=acos(std::min(1.,fabs(u.normal.dot(child[j].normal))))*180/M_PI;
    off+=fabs(u.normal.dot(child[j].v.mu-u.v.mu));
   }
   angle+=ang;offset+=off;
  }else leaves.push_back(u.v);
  r.num=leaves.size()-r.begin;assert(r.num==(split&&eligible?occ:1));
  if(split)detail<<g[0]<<','<<g[1]<<','<<g[2]<<','<<a.n<<','<<u.k<<','<<eligible<<','<<r.num<<','<<ang/occ<<','<<off/occ<<','<<u.l[0]<<','<<u.l[1]<<','<<u.l[2]<<'\n';
 }
 long long count=0;
 for(auto&v:leaves){count+=v.n;v.alpha*=.45*Vbox/covered;}
 assert(covered==count&&covered>0&&err<1e-9);
 if(audit){ident.close();spectra.close();}
 std::ofstream f(std::string(path)+"/stats");
 f<<"points,occupied,legal,flat,single,sparse,eligible,parents,children,coarse_pts,fine_pts,volume,angle_deg,offset_m,moment_error,build_ms,index_bytes\n"
 <<std::setprecision(16)<<n<<','<<nc<<','<<legal<<','<<flat<<','<<single<<','<<sparse<<','<<can<<','<<legal-(split?can:0)<<','<<children<<','<<covered-nfine<<','<<nfine<<','<<Vbox<<','<<angle/std::max(1,children)<<','<<offset/std::max(1,children)<<','<<err<<','<<1000*(omp_get_wtime()-start)<<','<<table.capacity()*sizeof(Cell)+leaves.capacity()*sizeof(Leaf)<<'\n';
}
namespace {
double bu,bv; int ru,rv;
struct Pixel97 {V pos=V::Zero();double x=0,y=0,h=0,alpha=0;};
struct Chart97 {
 M rot;V tr,n;double inv;int rows,cols,count=0;
 std::vector<Pixel97> box;
};
struct Parent97 {
 std::vector<Chart97> charts;
 M response=M::Zero();int count=0; bool reject=false;
};
std::map<int,Parent97> groups97;
std::vector<Parent97*> active97;
bool plane97=false;
void load97(const char*path){
 active97.assign(leaves.size(),nullptr);
 plane97=getenv("PLANE97");
 int legal=0;for(auto &l:leaves)legal+=l.n;
 std::ifstream in(getenv("CHART97"),std::ios::binary);assert(in);
 auto get=[&](auto &x){in.read((char*)&x,sizeof x);assert(in);};
 get(bu);get(bv);ru=ceil(bu*20);rv=ceil(bv*20);assert(ru>0&&rv>0&&ru<=2&&rv<=2);
 while(in.peek()!=EOF){
  Key g;V mean;T t;double var;int rows,cols,n;
  get(g);in.read((char*)mean.data(),24);in.read((char*)t.data(),128);get(var);get(rows);get(cols);get(n);
  auto &c=cell(g);auto it=parents.find(g);
  bool ok=c.num==1&&it!=parents.end();
  auto &a=groups97[ok?c.begin:-1];Chart97 h;
  h.rot=t.topLeftCorner<3,3>();h.tr=t.topRightCorner<3,1>();h.n=h.rot.row(2).transpose();h.inv=1/var;h.rows=rows;h.cols=cols;
  if(ok){
   auto &p=it->second;
   if(fabs(p.n.dot(h.n))<.9396926207859084||fabs(p.n.dot(mean-p.mu))>std::min(.1,2*p.sigma))a.reject=true;
  }
  assert(rows*cols>=n&&n>=6&&rows<=100&&cols<=100);
  if(ok&&!a.reject)h.box.resize(rows*cols);
  for(int j=0;j<n;j++){
   int i,m;Pixel97 v;get(i);get(m);get(v.h);in.read((char*)v.pos.data(),24);get(v.x);get(v.y);assert(lround(v.x*20)==i/rows&&lround(v.y*20)==i%rows);
   assert(in&&i>=0&&i<rows*cols&&m>0&&key(v.pos)==g);
   if(h.box.empty())continue;
   h.count+=m;v.alpha=m;h.box[i]=v;
  }
  if(!h.box.empty()){a.count+=h.count;a.charts.push_back(std::move(h));}
 }
 double worst=0;int charts=0,pixels=0;size_t bytes=0;
 for(auto it=groups97.begin();it!=groups97.end();){
  auto &a=it->second;if(a.reject||a.count==0){it=groups97.erase(it);continue;}
  auto &l=leaves[it->first];double mass=.45*Vbox*l.n/legal,integral=0;
  for(auto &h:a.charts){
   charts++;a.response+=double(h.count)/a.count*h.n*h.n.transpose();
   double scale=bu*bv*(256./225)*sqrt(2*M_PI/h.inv);
   bytes+=h.box.capacity()*sizeof(Pixel97);
   for(auto &px:h.box)if(px.alpha>0){
    px.alpha*=mass/a.count/scale;integral+=px.alpha*scale;pixels++;
   }
  }
  worst=std::max(worst,fabs(integral/mass-1));
  assert(worst<1e-10&&fabs(a.response.trace()-1)<1e-10);++it;
 }
 std::ofstream(path+std::string("/map97"))<<std::setprecision(17)<<groups97.size()<<" "<<charts<<" "<<pixels<<" "<<worst<<" "<<bytes<<std::endl;
}
struct Sum{
 int footprint=0;
 double cost=0,fmass=0;int hits=0,fine=0,tests=0;
 H h=H::Zero();W g=W::Zero();
 void add(V r,V t){
   V x=r+t;double den=.55,best=1e100,fm=0;bool fineBest=false;
   bool surface=false;M q=M::Zero();V b=V::Zero();
   if(x.cwiseAbs().maxCoeff()<1e9){
    auto g=key(x);
    for(int k=0;k<7;k++){
     auto v=g;if(k)v[(k-1)/2]+=k%2?1:-1;
     const auto &c=cell(v); tests+=c.num;
     for(int j=0;j<c.num;j++){
      const auto &l=leaves[c.begin+j];
      auto *patch=active97[c.begin];
      if(patch){
       for(const auto&h:patch->charts){
        V z=h.rot*x+h.tr;
        int u=int(std::floor(z.x()*20+.5)),v0=int(std::floor(z.y()*20+.5));

        if(unsigned(u)<unsigned(h.cols)&&unsigned(v0)<unsigned(h.rows)){
          const auto &px=h.box[u*h.rows+v0];
          if(px.alpha>0){
           double dist=(x-px.pos).squaredNorm();
           if(dist<=.09){surface=true;if(dist<best){best=dist;fineBest=true;}}
          }
        }
        for(int i=std::max(0,u-ru);i<=std::min(h.cols-1,u+ru);i++)
        for(int j=std::max(0,v0-rv);j<=std::min(h.rows-1,v0+rv);j++){
          const auto& px=h.box[i*h.rows+j];if(!px.alpha)continue;
          double du=z.x()-px.x,dv=z.y()-px.y;
          double U=bu*bu-du*du,W=bv*bv-dv*dv;if(U<=0||W<=0)continue;
          double err=z.z()-(plane97?0:px.h);
          double l=U*W/(bu*bu*bv*bv);
          double a=px.alpha*std::exp(-.5*h.inv*err*err)*l*l;
          den+=a;fm+=a;
          V grad(4*du/U,4*dv/W,h.inv*err);
          V curv(4*(bu*bu+du*du)/(U*U),4*(bv*bv+dv*dv)/(W*W),h.inv);
          b.noalias()+=h.rot.transpose()*(a*grad);
          q.noalias()+=h.rot.transpose()*(a*curv).asDiagonal()*h.rot;
        }
       }
       continue;
      }
      V e=x-l.mu,y=l.Q*e;
      double dist=e.squaredNorm(),a=l.alpha*std::exp(-.5*std::max(0.,e.dot(y)));
      if(dist<=3*l.h*l.h&&dist<best){best=dist;fineBest=l.h<1;}
      den+=a;if(l.h<1)fm+=a;
      q+=a*l.Q;b+=a*y;
     }
    }
   }
   footprint+=surface;hits+=best<1e100;fine+=fineBest;cost-=std::log(den);
   assert(std::isfinite(den)&&fm/den<=1+1e-12);
   if(den==.55)return;
   fmass+=fm/den;
   M j; j<<0,r.z(),-r.y(),-r.z(),0,r.x(),r.y(),-r.x(),0;j*=.2;
   q/=den;b/=den;
   M qj=q*j;
   h.topLeftCorner<3,3>()+=q;h.topRightCorner<3,3>()+=qj;
   h.bottomRightCorner<3,3>().noalias()+=j.transpose()*qj;
   g.head<3>()+=b;g.tail<3>().noalias()+=j.transpose()*b;
 }
};
Sum eval8(const float*p,int n,int stride,const T&t){
 Sum sums[8];M rot=t.topLeftCorner<3,3>();V tr=t.topRightCorner<3,1>();
 #pragma omp parallel for num_threads(8) schedule(static)
 for(int k=0;k<8;k++){
  for(int i=n*k/8;i<n*(k+1)/8;i++)sums[k].add(rot*readp(p+stride*i),tr);
 }
 Sum s;
 for(auto&a:sums){s.footprint+=a.footprint;s.cost+=a.cost;s.hits+=a.hits;s.fine+=a.fine;s.fmass+=a.fmass;s.tests+=a.tests;s.g+=a.g;s.h+=a.h;}
 s.h.bottomLeftCorner<3,3>()=s.h.topRightCorner<3,3>().transpose();
 return s;
}
T move8(T t,W d){
 V a=d.tail<3>()/5;
 if(a.norm()>0)t.topLeftCorner<3,3>()=AngleAxisd(a.norm(),a.normalized()).toRotationMatrix()*t.topLeftCorner<3,3>();
 t.topRightCorner<3,1>()+=d.head<3>();
 return t;
}
}
void diagnose9(const float*p,int n,int stride,const T&t,const Sum &s){
 std::ofstream o(report+"/linear",std::ios::app);
 double coarse=0,fine=0,out=0,maximum=0;
 for(int i=0;i<n;i++){
  V x=t.topLeftCorner<3,3>()*readp(p+stride*i)+t.topRightCorner<3,1>();auto g=key(x);
  double a=0,b=0,m=0;
  for(int k=0;k<7;k++){
   auto v=g;if(k)v[(k-1)/2]+=k%2?1:-1;
   const auto&c=cell(v);
   for(int j=0;j<c.num;j++){
    const auto&l=leaves[c.begin+j];V e=x-l.mu;
    double y=l.alpha*exp(-.5*std::max(0.,e.dot(l.Q*e)));
    (l.h==1?a:b)+=y;m=std::max(m,y);
   }
  }
  double den=.55+a+b;coarse+=a/den;fine+=b/den;out+=.55/den;maximum+=m/den;
 }
 assert(fabs(fine-s.fmass)<1e-7&&fabs(coarse+fine+out-n)<1e-6);
 o<<std::setprecision(17)<<coarse/n<<" "<<fine/n<<" "<<out/n<<" "<<maximum/n<<" "<<s.g.norm()<<" "<<s.h.trace();
 for(int i=0;i<6;i++)o<<" "<<s.g[i];
 for(int i=0;i<36;i++)o<<" "<<s.h.data()[i];
 o<<std::endl;
}
static Sum terminal;
Receipt solve(const float*p,int n,int stride,const float*guess,float*out){
 double start=omp_get_wtime();
 T t=Map<const Matrix4f>(guess).cast<double>();
 Sum s=eval8(p,n,stride,t);
 Receipt a{};a.start=s.cost;a.queries=s.tests;
 static int call=0;bool diagnosticOnly=legacy&&audit&&(++call>1||getenv("R9_SEED_ONLY"));
 for(int j=0;!diagnosticOnly&&j<35&&s.hits>=250;j++){
   SelfAdjointEigenSolver<H> es(s.h);if(es.info()!=Success)break;
   W z=es.eigenvalues(),y=-es.eigenvectors().transpose()*s.g;
   for(int k=0;k<6;k++)y[k]=z[k]>z[5]*1e-9?y[k]/z[k]:0;
   W d=es.eigenvectors()*y;
   if(!d.allFinite())break;
   d/=std::max({1.,d.head<3>().norm()/.25,d.tail<3>().norm()/(5*M_PI/90)});
   T u=move8(t,d).cast<float>().cast<double>();
   Sum trial=eval8(p,n,stride,u);a.it++;a.queries+=trial.tests;
   if(getenv("REPLAY85")&&s.fmass>0&&trial.fmass>0){
    int crosses=0;
    for(int i=0;i<n;i++){
     V src=readp(p+stride*i),x=t.topLeftCorner<3,3>()*src+t.topRightCorner<3,1>(),y=u.topLeftCorner<3,3>()*src+u.topRightCorner<3,1>();
     auto& c=cell(key(x)); if(!c.num||key(x)!=key(y)||!active97[c.begin])continue;
     for(auto& h:active97[c.begin]->charts){
      V a=h.rot*x+h.tr,b=h.rot*y+h.tr;
      int r=lround(a.x()*20),w=lround(a.y()*20);
      if(unsigned(r)>=unsigned(h.cols)||unsigned(w)>=unsigned(h.rows)||(r==lround(b.x()*20)&&w==lround(b.y()*20)))continue;
      auto& v=h.box[r*h.rows+w];
      if(v.alpha>0&&(x-v.pos).norm()<=.30&&std::max(fabs(a.x()-v.x),fabs(b.x()-v.x))<bu&&std::max(fabs(a.y()-v.y),fabs(b.y()-v.y))<bv)crosses++;
     }
    }
    std::cerr<<"cross98 "<<crosses<<" "<<s.cost<<" "<<trial.cost<<std::endl;
   }
   if(trial.hits<250||trial.cost>s.cost)break;
   s=trial;t=u;a.moves++;
   if(d.norm()<=.01)break;
 }
 Map<Matrix4f> result(out);result=t.cast<float>();
 terminal=s;a.hits=s.hits;a.fine=s.fine;a.mass=s.fmass;a.end=s.cost;a.ms=1000*(omp_get_wtime()-start);
 if(audit){
  T seed=Map<const Matrix4f>(guess).cast<double>();
  diagnose9(p,n,stride,seed,eval8(p,n,stride,seed));
 }
 return a;
}
void check8(){
 assert(key(V(-.2,-1.2,.5))==Key({-1,-2,0}));
 Sum empty;empty.add(V::Zero(),V::Constant(1e8));assert(empty.hits==0&&fabs(empty.cost+log(.55))<1e-10);
 double worst=0;
 for(int k=0;k<12;k++){
  V x=leaves[k].mu+V(.013,.017,.021),p(2,-3,1);
  T t=T::Identity();t.topRightCorner<3,1>()=x-p;
  auto f=[&](T u){Sum s;s.add(u.topLeftCorner<3,3>()*p,u.topRightCorner<3,1>());return s;};
  Sum s=f(t);double q=.55;
  for(auto&l:leaves){
    auto a=key(l.mu),b=key(x);
    if(abs(a[0]-b[0])+abs(a[1]-b[1])+abs(a[2]-b[2])<=1){
     V e=x-l.mu;q+=l.alpha*exp(-.5*e.dot(l.Q*e));
    }
  }
  assert(fabs(s.cost+log(q))<1e-7);
  for(int i=0;i<6;i++){
   W d=W::Unit(i)*1e-6;
   double num=(f(move8(t,d)).cost-f(move8(t,-d)).cost)/2e-6;
   worst=std::max(worst,fabs(num-s.g[i])/(1+fabs(num)));
  }
 }
 std::cout<<"finite_diff "<<worst<<std::endl;assert(worst<1e-4);
}
namespace {
struct Node {
 Cell coarse,fine;
 const Plane* plane=nullptr;
 std::vector<const Plane*> anchors;
 double dist=1e100;
 V arm=V::Zero();
};
std::vector<Node> nodes;
std::ofstream trace;
bool enabled=false,shuffle7=false;
unsigned hashed(Key k,unsigned seed){
 for(int x:k){
  seed^=unsigned(x)+0x9e3779b9u+(seed<<6)+(seed>>2);
  seed^=seed>>16; seed*=0x7feb352du; seed^=seed>>15;
 }
 return seed;
}
bool single(const H& h,int count,V& d,double& ratio){
 double eps=1e-10*std::max(1.,h.norm());
 SelfAdjointEigenSolver<M> r(h.bottomRightCorner<3,3>());
 if(r.info()!=Success||r.eigenvalues()[0]<-eps)return false;
 M s=h.topLeftCorner<3,3>();
 for(int i=0;i<3;i++){
  V a=h.topRightCorner<3,3>()*r.eigenvectors().col(i);
  if(r.eigenvalues()[i]>eps)s-=a*a.transpose()/r.eigenvalues()[i];
  else if(a.norm()>1e-8*std::max(1.,h.norm()))return false;
 }
 SelfAdjointEigenSolver<M> e((s+s.transpose())*.5);
 if(e.info()!=Success)return false;
 V v=e.eigenvalues();
 if(!count||v[0]<-eps||v[2]<count*1e-4)return false;
 ratio=std::max(0.,v[0])/v[2];
 d=e.eigenvectors().col(0);
 return ratio<=.10&&v[1]>.10*v[2]&&v[1]>=2*std::max(v[0],eps);
}
bool direction(H* h,int* count,int seen,V& d,double& ratio){
 int n=count[0]+count[1];V a,b;double unused;
 return n>=250&&n*5>=seen&&std::min(count[0],count[1])>=100&&
  single(h[0]+h[1],n,d,ratio)&&single(h[0],count[0],a,unused)&&single(h[1],count[1],b,unused)&&
  std::min({fabs(a.dot(b)),fabs(a.dot(d)),fabs(b.dot(d))})>=.9396926207859084;
}
// 30 cm is smaller than the 50 cm cell width, hence 27 keys suffice.
int contrast(const V& x){
 Key k=key(2*x);double best=1e100;const Plane* nearest=nullptr;
 for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)for(int l=-1;l<=1;l++){
  auto it=children9.find({k[0]+i,k[1]+j,k[2]+l});
  if(it==children9.end())continue;
  double r=(x-it->second.mu).squaredNorm();
  if(r<best){best=r;nearest=&it->second;}
 }
 if(!nearest||best>.09)return -1;
 return fabs(nearest->n.dot(x-nearest->mu))>nearest->sigma;
}
bool uniqueLocal(const Plane& a,const V& d){
 return contrast(a.mu+.5*d)==1&&contrast(a.mu-.5*d)==1;
}
}
void build8(const float*p,int n,int stride,bool split,const char*path){
 enabled=getenv("GATE89");
 buildBase(p,n,stride,false,path);load97(path);
 nodes.resize(table.size());
 for(size_t i=0;i<table.size();i++){
  auto &u=nodes[i];u.coarse=table[i];if(!u.coarse.num)continue;
  auto it=parents.find(u.coarse.key);if(it!=parents.end())u.plane=&it->second;
 }
 trace.open(std::string(path)+"/selection.csv");
 trace<<"seen,group0,group1,qualified,ratio,dx,dy,dz,selection_ms,replaced,footprint,fine,mass,start,end,fd,checks"<<std::endl<<std::setprecision(16);
}
Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 if(!enabled)return solve(p,n,stride,guess,out);
 double start=omp_get_wtime();
 T t=Map<const Matrix4f>(guess).cast<double>();
 std::vector<int> seen;
 for(int i=0;i<n;i++){
  V r=t.topLeftCorner<3,3>()*readp(p+i*stride),x=r+t.topRightCorner<3,1>();
  auto& c=cell(key(x));if(!c.num)continue;
  int id=&c-table.data();auto &u=nodes[id];
  double v=(x-leaves[c.begin].mu).squaredNorm();
  if(u.dist==1e100)seen.push_back(id);
  if(v<u.dist){u.arm=r;u.dist=v;}
 }
 H h[2]={H::Zero(),H::Zero()};int count[2]={};
 for(int id:seen){
  auto& u=nodes[id];u.dist=1e100;

  if(!u.plane)continue;
  int g=hashed(u.coarse.key,0)&1;
  W j;j<<u.plane->n,u.arm.cross(u.plane->n)/5.;
  h[g].noalias()+=j*j.transpose();count[g]++;
 }
 V d=V::Zero();double ratio=-1;int projected=0,anchors=0;
 bool ok=direction(h,count,seen.size(),d,ratio);
 if(!ok)d.setZero();
 std::vector<int> selected;
 if(ok&&!getenv("OFF97"))for(int id:seen){
  auto &u=nodes[id];auto v=groups97.find(u.coarse.begin);
  if(v==groups97.end())continue;
  double a=d.dot(u.plane->n);
  if(d.dot(v->second.response*d)>a*a){
    active97[u.coarse.begin]=&v->second;selected.push_back(u.coarse.begin);
  }
 }
 double ms=1000*(omp_get_wtime()-start);
 double worst=0;int num=0;
 if(getenv("REPLAY85"))for(int id:selected){
  if(num>=24)break;
  const auto&h=active97[id]->charts.front();
  for(auto&px:h.box)if(px.alpha>0){
   V x=px.pos,p0(2,-3,1);if((x.array()-x.array().round()).abs().minCoeff()<1e-4)continue;
   bool safe=true;auto g=key(x);
   for(int m=0;m<7;m++){
    auto v=g;if(m)v[(m-1)/2]+=m%2?1:-1;
    auto &c=cell(v);if(!c.num||!active97[c.begin])continue;
    for(auto&l:active97[c.begin]->charts){
     V z=(l.rot*x+l.tr)*20;
     for(int q=0;q<2;q++)if(fabs(fabs(z[q]-round(z[q]))-.5)<1e-3)safe=false;
    }
   }
   if(!safe)continue;
   T seed=T::Identity();seed.topRightCorner<3,1>()=x-p0;
   auto fun=[&](T u){Sum s;s.add(u.topLeftCorner<3,3>()*p0,u.topRightCorner<3,1>());return s;};
   Sum s=fun(seed);if(!s.footprint||s.fmass<=0)continue;
   for(int j=0;j<6;j++){
    W delta=W::Unit(j)*1e-6;
    double fd=(fun(move8(seed,delta)).cost-fun(move8(seed,-delta)).cost)/2e-6;
    double err=fabs(fd-s.g[j])/(1+fabs(s.g[j]));assert(err<=1e-5);worst=std::max(worst,err);
   }
   num++;break;
  }
 }
 auto result=solve(p,n,stride,guess,out);
 trace<<seen.size()<<','<<count[0]<<','<<count[1]<<','<<ok<<','<<ratio<<','<<d.x()<<','<<d.y()<<','<<d.z()<<','<<ms<<','<<selected.size()<<','<<terminal.footprint<<','<<terminal.fine<<','<<terminal.fmass<<','<<result.start<<','<<result.end<<','<<worst<<','<<num<<std::endl;
 for(int id:selected)active97[id]=nullptr;
 return result;
}
