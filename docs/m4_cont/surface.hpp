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
