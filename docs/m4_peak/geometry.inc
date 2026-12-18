namespace {
struct Node {
 Cell coarse,fine;
 const Plane* plane=nullptr;
 std::vector<const Plane*> anchors;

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
constexpr int radius=11,width=23;
using Scores=std::array<double,width*width>;
struct Field{
 Key lo,hi;int nx,ny;
 std::vector<float> a;
 size_t index(int x,int y,int z)const{return (size_t(z-lo[2])*ny+y-lo[1])*nx+x-lo[0];}
 void build(const float*p,int n,int stride){
  lo=hi=key(5*readp(p));
  for(int i=0;i<n;i++){
   auto k=key(5*readp(p+i*stride));
   for(int j=0;j<3;j++){lo[j]=std::min(lo[j],k[j]);hi[j]=std::max(hi[j],k[j]);}
  }
  for(int j=0;j<3;j++){lo[j]-=24;hi[j]+=24;}
  nx=hi[0]-lo[0]+1;ny=hi[1]-lo[1]+1;
  a.assign(size_t(nx)*ny*(hi[2]-lo[2]+1),0);
  for(int i=0;i<n;i++){
   V x=readp(p+i*stride);auto k=key(5*x);
   for(int u=k[0]-2;u<=k[0]+2;u++)for(int v=k[1]-2;v<=k[1]+2;v++)for(int w=k[2]-2;w<=k[2]+2;w++){
    double r2=(x-.2*V(u+.5,v+.5,w+.5)).squaredNorm();
    if(r2<=.09){auto& y=a[index(u,v,w)];y=std::max(y,float(exp(-50*r2)));}
   }
  }
 }
 const float* patch(const V& x)const{
  auto k=key(5*x);
  for(int j=0;j<3;j++)if(k[j]<lo[j]+radius||k[j]>hi[j]-radius)return nullptr;
  return &a[index(k[0]-radius,k[1]-radius,k[2])];
 }
 float at(const float* q,int i)const{return q[i/width*nx+i%width];}
} field;
bool strictPeak(const Scores& s,int i){
 if(i<width||i>=width*(width-1)||i%width==0||i%width==width-1)return false;
 for(int r=-1;r<=1;r++)for(int c=-1;c<=1;c++)
   if((r||c)&&s[i]<=s[i+r*width+c])return false;
 return true;
}
bool nearby(const Scores& s,int i){
 for(int r=-1;r<=1;r++)for(int c=-1;c<=1;c++)if(strictPeak(s,i+r*width+c))return true;
 return false;
}
V shiftPeak(int i){return .2*V(i%width-radius,i/width-radius,0);}
struct Surface{double coarse,fine,sigma;int id;};
bool samplePlane(const V& x,int id,Surface& z){
 if(id<0||!nodes[id].plane)return false;
 const auto& u=nodes[id];
 double best=1e100;const Plane* child=nullptr;
 for(auto a:u.anchors){
  double d=(x-a->mu).squaredNorm();if(d<best){child=a;best=d;}
 }
 if(best>.09)return false;
 z={fabs(u.plane->n.dot(x-u.plane->mu)),fabs(child->n.dot(x-child->mu)),child->sigma,id};
 return true;
}
void dedup(std::vector<int>& a){
 std::sort(a.begin(),a.end());a.erase(std::unique(a.begin(),a.end()),a.end());
}
}
void build8(const float*p,int n,int stride,bool split,const char*path){
 enabled=split&&getenv("GEOMETRY");
 if(!enabled){buildBase(p,n,stride,split,path);return;}
 field.build(p,n,stride);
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
 trace<<"probes,raw,stable,qualified,peakA,peakB,scoreA,scoreB,common,eligible,pairs,wins,selected,different,selection_ms\n"<<std::setprecision(16);
}
Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 if(!enabled)return solve(p,n,stride,guess,out);
 double start=omp_get_wtime();
 T t=Map<const Matrix4f>(guess).cast<double>();
 std::vector<int> pool,use;
 int K=std::min(n,1024);
 std::vector<V> pts(K);
 std::vector<const float*> ptr(K);
 Scores half[2]={},sum{};
 for(int j=0;j<K;j++){
  int i=(2LL*j+1)*n/(2*K);
  pts[j]=t.topLeftCorner<3,3>()*readp(p+i*stride)+t.topRightCorner<3,1>();
  ptr[j]=field.patch(pts[j]);if(!ptr[j])continue;
  auto& h=half[j%2];
  for(int y=0;y<width;y++)for(int x=0;x<width;x++)h[y*width+x]+=ptr[j][y*field.nx+x];
 }
 std::vector<int> peaks;int raw=0;
 for(int i=0;i<width*width;i++)sum[i]=half[0][i]+half[1][i];
 for(int i=0;i<width*width;i++)if(strictPeak(sum,i)){
  raw++;if(nearby(half[0],i)&&nearby(half[1],i))peaks.push_back(i);
 }
 std::stable_sort(peaks.begin(),peaks.end(),[&](int a,int b){return sum[a]>sum[b];});
 int a=peaks.empty()?-1:peaks.front(),b=-1;
 for(int i:peaks)if((shiftPeak(i)-shiftPeak(a)).squaredNorm()>=1.-1e-12){b=i;break;}
 std::vector<int> common;
 if(b>=0)for(int j=0;j<K;j++)if(ptr[j]&&field.at(ptr[j],a)&&field.at(ptr[j],b))common.push_back(j);
 bool ok=common.size()>=250;
 int pairs=0,wins=0;
 if(ok)for(int j=0;j<K;j++){
  Surface z[2];bool valid=true;
  for(int h=0;h<2;h++){
   V x=pts[j]+shiftPeak(h?b:a);
   auto &c=cell(key(x));int id=&c-table.data();
   if(!c.num||nodes[id].fine.num<=1){valid=false;continue;}
   pool.push_back(id);
   if(!samplePlane(x,id,z[h]))valid=false;
  }
  if(!valid||!ptr[j]||!field.at(ptr[j],a)||!field.at(ptr[j],b))continue;
  pairs++;
  if(fabs(z[0].fine-z[1].fine)>std::max({fabs(z[0].coarse-z[1].coarse),z[0].sigma,z[1].sigma})){
   wins++;use.push_back(z[0].id);use.push_back(z[1].id);
  }
 }
 dedup(pool);dedup(use);
 assert(std::includes(pool.begin(),pool.end(),use.begin(),use.end()));
 std::sort(pool.begin(),pool.end(),[](int a,int b){
  auto x=hashed(nodes[a].coarse.key,7),y=hashed(nodes[b].coarse.key,7);
  return x==y?a<b:x<y;
 });
 auto available=pool.size();pool.resize(use.size());
 std::sort(pool.begin(),pool.end());std::sort(use.begin(),use.end());
 trace<<K<<','<<raw<<','<<peaks.size()<<','<<ok<<','<<a<<','<<b<<','<<(a<0?0:sum[a]/K)<<','<<(b<0?0:sum[b]/K)<<','<<common.size()<<','<<available<<','<<pairs<<','<<wins<<','<<use.size()<<','<<(pool!=use)<<','<<1000*(omp_get_wtime()-start)<<'\n';
 auto &active=shuffle7?pool:use;
 for(int id:active)table[id]=nodes[id].fine;
 auto result=solve(p,n,stride,guess,out);
 for(int id:active)table[id]=nodes[id].coarse;
 return result;
}
