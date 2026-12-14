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
 enabled=split&&getenv("GEOMETRY");
 if(!enabled){buildBase(p,n,stride,split,path);return;}
 shuffle7=std::string(getenv("GEOMETRY"))=="Shuffle";
 std::string dir=std::string(path)+"/coarse";
 std::filesystem::create_directory(dir);
 buildBase(p,n,stride,false,dir.c_str());
 auto coarse=std::move(table);auto base=std::move(leaves);
 table.clear();leaves.clear();
 buildBase(p,n,stride,true,path);
 assert(table.size()==coarse.size());
 nodes.resize(table.size());
 for(size_t i=0;i<table.size();i++){
  auto &u=nodes[i];u.coarse=coarse[i];u.fine=table[i];
  if(!u.coarse.num){assert(!u.fine.num);continue;}
  assert(u.coarse.key==u.fine.key&&u.fine.num);
  auto it=parents.find(u.coarse.key);if(it!=parents.end())u.plane=&it->second;
  if(u.fine.num>1){
   int npts=0;
   for(int j=0;j<u.fine.num;j++){
    auto &l=leaves[u.fine.begin+j];npts+=l.n;
    auto f=children9.find(key(2*l.mu));
    if(f!=children9.end())u.anchors.push_back(&f->second);
   }
   assert(npts==base[u.coarse.begin].n);
   auto start=base.size();
   for(int j=0;j<u.fine.num;j++)base.push_back(leaves[u.fine.begin+j]);
   u.fine.begin=int(start);
  }
 }
 table.swap(coarse);leaves.swap(base);
 trace.open(std::string(path)+"/selection.csv");
 trace<<"seen,group0,group1,qualified,ratio,dx,dy,dz,eligible,projected,anchors,selected,different,selection_ms\n"<<std::setprecision(16);
}
Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 if(!enabled)return solve(p,n,stride,guess,out);
 double start=omp_get_wtime();
 T t=Map<const Matrix4f>(guess).cast<double>();
 std::vector<int> seen,pool,use;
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
  if(u.fine.num>1)pool.push_back(id);
  if(!u.plane)continue;
  int g=hashed(u.coarse.key,0)&1;
  W j;j<<u.plane->n,u.arm.cross(u.plane->n)/5.;
  h[g].noalias()+=j*j.transpose();count[g]++;
 }
 V d=V::Zero();double ratio=-1;int projected=0,anchors=0;
 bool ok=direction(h,count,seen.size(),d,ratio);
 if(ok){
  for(int id:pool){
   auto &u=nodes[id];if(!u.plane)continue;
   bool choose=false;
   for(auto a:u.anchors)if(fabs(a->n.dot(d))>fabs(u.plane->n.dot(d))){
    projected++;
    if(uniqueLocal(*a,d)){anchors++;choose=true;}
   }
   if(choose)use.push_back(id);
  }
 }else d.setZero();
 std::sort(pool.begin(),pool.end(),[](int a,int b){
  auto x=hashed(nodes[a].coarse.key,7),y=hashed(nodes[b].coarse.key,7);
  return x==y?a<b:x<y;
 });
 auto available=pool.size();pool.resize(use.size());
 std::sort(pool.begin(),pool.end());std::sort(use.begin(),use.end());
 trace<<seen.size()<<','<<count[0]<<','<<count[1]<<','<<ok<<','<<ratio<<','<<d.x()<<','<<d.y()<<','<<d.z()<<','<<available<<','<<projected<<','<<anchors<<','<<use.size()<<','<<(pool!=use)<<','<<1000*(omp_get_wtime()-start)<<'\n';
 auto &active=shuffle7?pool:use;
 for(int id:active)table[id]=nodes[id].fine;
 auto result=solve(p,n,stride,guess,out);
 for(int id:active)table[id]=nodes[id].coarse;
 return result;
}
