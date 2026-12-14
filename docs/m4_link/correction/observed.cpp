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
 int n=0;V s=V::Zero();M neg=M::Zero(),q=M::Zero();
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
struct Cell{Key key;int begin=0,num=0,alt=-1;};
std::vector<Cell> table;
std::vector<Leaf> leaves;
Cell& cell(Key k){
 size_t i=(unsigned(k[0])*73856093u^unsigned(k[1])*19349663u^unsigned(k[2])*83492791u)&(table.size()-1);
 while(table[i].num&&table[i].key!=k)i=(i+1)&(table.size()-1);
 return table[i];
}
V readp(const float*p){return Map<const Vector3f>(p).cast<double>();}
double Vbox;
std::vector<Leaf> parents;
std::vector<unsigned char> selected;
std::ofstream diag;
bool linkOn=false;

}
void build8(const float*p,int n,int stride,bool split,const char*path){
 diag.open(std::string(path)+"/link.csv");
 diag<<"weak,ratio,dx,dy,dz,chosen,active_ms\n";
 linkOn=getenv("LINK_ON")!=nullptr;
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
  Key g=order[i].first;Moments a,b[8];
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
  Cell& r=cell(g);assert(!r.num);r.key=g;r.begin=leaves.size();
  double ang=0,off=0;
  if(split&&eligible){
   r.alt=parents.size();parents.push_back(u.v);nfine+=a.n;children+=occ;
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
 for(auto&v:parents)v.alpha*=.45*Vbox/covered;
 assert(covered==count&&covered>0&&err<1e-9);
 std::ofstream f(std::string(path)+"/stats");
 f<<"points,occupied,legal,flat,single,sparse,eligible,parents,children,coarse_pts,fine_pts,volume,angle_deg,offset_m,moment_error,build_ms,index_bytes\n"
 <<std::setprecision(16)<<n<<','<<nc<<','<<legal<<','<<flat<<','<<single<<','<<sparse<<','<<can<<','<<legal-(split?can:0)<<','<<children<<','<<covered-nfine<<','<<nfine<<','<<Vbox<<','<<angle/std::max(1,children)<<','<<offset/std::max(1,children)<<','<<err<<','<<1000*(omp_get_wtime()-start)<<','<<table.capacity()*sizeof(Cell)+(parents.capacity()+leaves.capacity())*sizeof(Leaf)<<'\n';
}
namespace {
struct Sum{
 double cost=0,fmass=0;int hits=0,fine=0,tests=0;
 H h=H::Zero();W g=W::Zero();
 H observed=H::Zero();H even=H::Zero();int en=0;
 void add(V r,V t,bool detail=true,bool half=false,bool measure=false){
   V x=r+t;double den=.55,best=1e100,fm=0;bool fineBest=false;
   M neg=M::Zero(),q=M::Zero();V b=V::Zero();
   if(x.cwiseAbs().maxCoeff()<1e9){
    auto g=key(x);
    for(int k=0;k<7;k++){
     auto v=g;if(k)v[(k-1)/2]+=k%2?1:-1;
     const auto &c=cell(v); tests+=c.num;
     bool coarse=!detail&&c.alt>=0;
     for(int j=0;j<(coarse?1:c.num);j++){
      const auto &l=coarse?parents[c.alt]:leaves[c.begin+j];
      V e=x-l.mu,y=l.Q*e;
      double dist=e.squaredNorm(),a=l.alpha*std::exp(-.5*std::max(0.,e.dot(y)));
      if(dist<=3*l.h*l.h&&dist<best){best=dist;fineBest=l.h<1;}
      den+=a;if(l.h<1)fm+=a;
      if(measure)neg.noalias()+=a*y*y.transpose();q+=a*l.Q;b+=a*y;
     }
    }
   }
   if(half)en+=best<1e100;hits+=best<1e100;fine+=fineBest;cost-=std::log(den);
   assert(std::isfinite(den)&&fm/den<=1+1e-12);
   if(den==.55)return;
   fmass+=fm/den;
   M j; j<<0,r.z(),-r.y(),-r.z(),0,r.x(),r.y(),-r.x(),0;j*=.2;
   q/=den;b/=den;
   M qj=q*j;
   if(measure){
    M info=q-neg/den+b*b.transpose();
    Matrix<double,3,6> J;J<<M::Identity(),j;
    H v=J.transpose()*info*J;
    observed+=v;
    if(half)even+=v;
   }else if(half){
    even.topLeftCorner<3,3>()+=q;even.topRightCorner<3,3>()+=qj;
    even.bottomRightCorner<3,3>().noalias()+=j.transpose()*qj;
   }
   h.topLeftCorner<3,3>()+=q;h.topRightCorner<3,3>()+=qj;
   h.bottomRightCorner<3,3>().noalias()+=j.transpose()*qj;
   g.head<3>()+=b;g.tail<3>().noalias()+=j.transpose()*b;
 }
};
Sum eval8(const float*p,int n,int stride,const T&t,bool groups=false){
 Sum sums[8];M rot=t.topLeftCorner<3,3>();V tr=t.topRightCorner<3,1>();
 #pragma omp parallel for num_threads(8) schedule(static)
 for(int k=0;k<8;k++){
  for(int i=n*k/8;i<n*(k+1)/8;i++)sums[k].add(rot*readp(p+stride*i),tr,selected[i],groups&&i%2==0,groups);
 }
 Sum s;
 for(auto&a:sums){s.observed+=a.observed;s.en+=a.en;s.even+=a.even;s.cost+=a.cost;s.hits+=a.hits;s.fine+=a.fine;s.fmass+=a.fmass;s.tests+=a.tests;s.g+=a.g;s.h+=a.h;}
 s.even.bottomLeftCorner<3,3>()=s.even.topRightCorner<3,3>().transpose();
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
struct Axis { int kind=-1; double ratio=-1; V d=V::Zero(); };
Axis classify(const H &h,int hits){
 Axis a;
 if(!hits||!h.allFinite())return a;
 double scale=std::max(1.,h.norm()),eps=scale*1e-10;
 M st=h.topLeftCorner<3,3>(),rt=h.bottomLeftCorner<3,3>();
 SelfAdjointEigenSolver<M> rr(h.bottomRightCorner<3,3>());
 if(rr.info()!=Success||rr.eigenvalues()[0]<-eps)return a;
 for(int k=0;k<3;k++){
  V b=rt.transpose()*rr.eigenvectors().col(k);
  double l=rr.eigenvalues()[k];
  if(l>eps)st-=b*b.transpose()/l;
  else if(b.norm()>1e-8*scale)return a;
 }
 SelfAdjointEigenSolver<M> t((st+st.transpose())*.5);
 V l=t.eigenvalues();
 if(t.info()!=Success||l[0]<-eps||l[2]/hits<1e-4)return a;
 a.ratio=std::max(0.,l[0])/l[2];
 a.kind=(l.array()<=.10*l[2]).count();
 if(a.kind==1){
  if(l[1]<2*std::max(eps,l[0]))a.kind=-1;
  else a.d=t.eigenvectors().col(0);
 }
 return a;
}
Axis qualify(const Sum&s,int n){
 if(s.hits<250||5*s.hits<n)return {};
 Axis a=classify(s.h,s.hits);
 if(a.kind!=1)return a;
 if(s.en<100||s.hits-s.en<100)return {};
 Axis x=classify(s.even,s.en),y=classify(s.h-s.even,s.hits-s.en);
 if(x.kind!=1||y.kind!=1||std::min({fabs(x.d.dot(y.d)),fabs(x.d.dot(a.d)),fabs(y.d.dot(a.d))})<.9396926207859084)return {};
 return a;
}
bool prefer(const V&x,const V&d){
 if(!x.allFinite()||x.cwiseAbs().maxCoeff()>1e8)return false;
 double score[2][3];
 for(int j=0;j<3;j++){
  V y=x+(j==0?0:j==1?.5:-.5)*d;
  for(int f=1;f>=0;--f){
   Sum q;q.add(V::Zero(),y,f);
   if(!q.hits||(j==0&&f&&!q.fine))return false;
   score[f][j]=-q.cost;
  }
 }
 auto gap=[&](int f){return score[f][0]-std::max(score[f][1],score[f][2]);};
 return gap(1)>std::max(0.,gap(0));
}

Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 double start=omp_get_wtime();
 T t=Map<const Matrix4f>(guess).cast<double>();
 selected.assign(n,0);
 Sum s=eval8(p,n,stride,t,linkOn);
 Axis ax; int count=0;
 if(linkOn){
  Sum test=s;test.h=s.observed;
  SelfAdjointEigenSolver<H> es(test.h,EigenvaluesOnly);
  if(es.info()==Success&&es.eigenvalues()[0]>=-1e-10*std::max(1.,test.h.norm()))ax=qualify(test,n);
 }
 if(ax.kind==1){
  #pragma omp parallel for num_threads(8) schedule(static) reduction(+:count)
  for(int i=0;i<n;i++){
   V x=t.topLeftCorner<3,3>()*readp(p+stride*i)+t.topRightCorner<3,1>();
   selected[i]=prefer(x,ax.d);count+=selected[i];
  }
  if(count)s=eval8(p,n,stride,t);
 }
 double gate=(omp_get_wtime()-start)*1000;
 diag<<ax.kind<<','<<ax.ratio<<','<<ax.d.x()<<','<<ax.d.y()<<','<<ax.d.z()<<','<<count<<','<<gate<<'\n';
 Receipt a{};a.start=s.cost;a.queries=s.tests;
 for(int j=0;j<35&&s.hits>=250;j++){
   SelfAdjointEigenSolver<H> es(s.h);if(es.info()!=Success)break;
   W z=es.eigenvalues(),y=-es.eigenvectors().transpose()*s.g;
   for(int k=0;k<6;k++)y[k]=z[k]>z[5]*1e-9?y[k]/z[k]:0;
   W d=es.eigenvectors()*y;
   if(!d.allFinite())break;
   d/=std::max({1.,d.head<3>().norm()/.25,d.tail<3>().norm()/(5*M_PI/90)});
   T u=move8(t,d).cast<float>().cast<double>();
   Sum trial=eval8(p,n,stride,u);a.it++;a.queries+=trial.tests;
   if(trial.hits<250||trial.cost>s.cost)break;
   s=trial;t=u;a.moves++;
   if(d.norm()<=.01)break;
 }
 Map<Matrix4f> result(out);result=t.cast<float>();
 a.hits=s.hits;a.fine=s.fine;a.mass=s.fmass;a.end=s.cost;a.ms=1000*(omp_get_wtime()-start);return a;
}
void check8(){
 H toy=H::Identity();toy(0,0)=.01;
 Sum sample;sample.h=toy;sample.even=.5*toy;sample.hits=500;sample.en=250;
 assert(qualify(sample,500).kind==1);
 sample.h(1,1)=.01;assert(qualify(sample,500).kind==2);
 sample.hits=0;assert(qualify(sample,500).kind==-1);
 assert(classify(-toy,500).kind==-1);
 double w=exp(-.5)/(.55+2*exp(-.5));
 assert(fabs(2*w-(w+ w)+(w-w)*(w-w))<1e-14);
 assert(key(V(-.2,-1.2,.5))==Key({-1,-2,0}));
 Sum empty;empty.add(V::Zero(),V::Constant(1e8));assert(empty.hits==0&&fabs(empty.cost+log(.55))<1e-10);
 double worst=0;
 for(bool fine:{false,true})for(int k=0;k<12;k++){
  V x=leaves[k].mu+V(.013,.017,.021),p(2,-3,1);
  T t=T::Identity();t.topRightCorner<3,1>()=x-p;
  auto f=[&](T u){Sum s;s.add(u.topLeftCorner<3,3>()*p,u.topRightCorner<3,1>(),fine);return s;};
  Sum measured;measured.add(p,x-p,fine,true,true);
  for(int l=0;l<3;l++){
   W dv=W::Unit(l)*1e-6;
   V num=(f(move8(t,dv)).g.head<3>()-f(move8(t,-dv)).g.head<3>())/2e-6;
   V col=measured.observed.col(l).head<3>();
   worst=std::max(worst,(num-col).norm()/(1+col.norm()));
  }
  Sum s=f(t);double q=.55;
  for(auto&c:table)for(int z=0;z<(fine||c.alt<0?c.num:1);z++){
    const auto&l=(!fine&&c.alt>=0)?parents[c.alt]:leaves[c.begin+z];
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
