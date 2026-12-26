#include <Eigen/Dense>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <cassert>
using namespace Eigen;
using namespace std;
using V=Vector3d;using K=array<int,3>;
K key(V x){return {int(floor(x.x())),int(floor(x.y())),int(floor(x.z()))};}
struct Pix{Vector2d mean=Vector2d::Zero(),ss=Vector2d::Zero();V pos;int count=0;};
struct Chart{
 size_t n=0;V sum,obs=V::Zero();Matrix4d T;MatrixXf h,w;
 int count=0,first=-1,valid=0;bool several=false;
 Matrix3d scatter=Matrix3d::Zero();double ss=0;
 map<int,Pix> pix;
};
int main(int argc,char**argv){
 ifstream f(argv[1],ios::binary);ofstream o(argv[2],ios::binary);
 assert(f&&o);map<K,Chart> tab;set<K> bad;
 auto get=[&](auto &x){f.read((char*)&x,sizeof x);};
 while(f.peek()!=EOF){
  size_t tag,n;double mid;V sum;get(tag);get(n);get(mid);f.read((char*)sum.data(),24);
  K k=key(2*sum/n);assert(!tab.count(k));auto &c=tab[k];c.n=n;c.sum=sum;
  f.read((char*)c.T.data(),128);int h,w;get(h);get(w);assert(h>0&&w>0&&h<=100&&w<=100);
  c.h.resize(h,w);c.w.resize(h,w);f.read((char*)c.h.data(),4*h*w);f.seekg(4*h*w,ios::cur);f.read((char*)c.w.data(),4*h*w);
  assert(f&&abs(c.T.topLeftCorner<3,3>().determinant()-1)<1e-8);
 }
 long total=0,covered=0,cross=0;double a[7];set<K> missing;
 while(cin.read((char*)a,sizeof a)){
  total++;V x=Map<V>(a),b=Map<V>(a+3);K p=key(x);
  if(p!=key(b)){bad.insert(p);bad.insert(key(b));cross++;}
  auto it=tab.find(key(2*x));if(it==tab.end()){missing.insert(p);continue;}
  auto &c=it->second; c.count++;c.obs+=x;
  V e=x-c.sum/c.n;c.scatter+=e*e.transpose();
  V z=(c.T*x.homogeneous()).head<3>();int u=lround(z.x()*20),v=lround(z.y()*20);
  if(u<0||v<0||u>=c.w.cols()||v>=c.w.rows()||!(c.w(v,u)>0))continue;
  if(c.first<0)c.first=a[6];else if(c.first!=a[6])c.several=true;
  double dh=z.z()-c.h(v,u);c.ss+=dh*dh;c.valid++;covered++;
  auto &px=c.pix[u*c.h.rows()+v];if(!px.count)px.pos=x;px.count++;Vector2d delta=z.head<2>()-px.mean;px.mean+=delta/px.count;px.ss+=delta.cwiseProduct(z.head<2>()-px.mean);
 }
 assert(cin.eof()&&cin.gcount()==0&&total==stol(argv[3]));
 auto put=[&](auto x){o.write((const char*)&x,sizeof x);};
 Vector2d totalSS=Vector2d::Zero();long df=0;double dummy=0;put(dummy);put(dummy);int kept=0;long assigned=0;
 for(auto &[k,c]:tab){
  K p=key(c.sum/c.n);
  assert(c.n==size_t(c.count)&&(c.obs-c.sum).norm()<1e-7*c.n);
  if(c.count<6||!c.several||c.pix.size()<6)missing.insert(p);
 }
 for(auto &[k,c]:tab){
  V mean=c.sum/c.n;K p=key(mean);if(missing.count(p)||bad.count(p))continue;
  SelfAdjointEigenSolver<Matrix3d> es(c.scatter/c.n);
  double var=max(.01*es.eigenvalues()[2],c.ss/c.valid);assert(var>0&&isfinite(var));
  put(p);o.write((char*)mean.data(),24);o.write((char*)c.T.data(),128);put(var);put(int(c.w.rows()));put(int(c.w.cols()));put(int(c.pix.size()));
  for(auto &[i,px]:c.pix){put(i);put(px.count);put(double(c.h.data()[i]));o.write((char*)px.pos.data(),24);assigned+=px.count;put(px.mean.x());put(px.mean.y());totalSS+=px.ss;df+=px.count-1;}
  kept++;
 }
 assert(df>0);o.seekp(0);Vector2d b=(7*totalSS/df).cwiseSqrt();assert(b.minCoeff()>0&&b.maxCoeff()<=.10);put(b.x());put(b.y());cout<<"df, SS, radii "<<df<<" "<<totalSS.transpose()<<" "<<b.transpose()<<endl;o.close();assert(o&&kept>0);cout<<total<<" "<<tab.size()<<" "<<covered<<" "<<cross<<" "<<bad.size()<<" "<<missing.size()<<" "<<kept<<" "<<assigned<<endl;
}
