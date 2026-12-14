// Single tracker, sequential calls. Only one map is read by workers at a time.
namespace {
std::vector<Cell> coarseTable;
std::vector<Leaf> coarseLeaves;
bool enabled=false;
std::ofstream trace;
void exchangeMaps(){
 table.swap(coarseTable);
 leaves.swap(coarseLeaves);
}
}
void build8(const float*p,int n,int stride,bool split,const char*path){
 enabled=split&&getenv("GUIDE_FIRST");
 if(enabled){
  std::string dir=std::string(path)+"/coarse";
  std::filesystem::create_directory(dir);
  buildBase(p,n,stride,false,dir.c_str());
  exchangeMaps();
  trace.open(std::string(path)+"/step.csv");
  trace<<"ci,accepted,initial_cost,coarse_cost,chits,coarse_ms,mi,mixed_start,mixed_end,mixed_ms,cx,cy,cz,rx,ry,rz,rw\n"<<std::setprecision(17);
 }
 buildBase(p,n,stride,split,path);
}
Receipt align8(const float*p,int n,int stride,const float*guess,float*out){
 if(!enabled)return solve(p,n,stride,guess,out,35);
 Matrix4f seed;
 exchangeMaps();
 Receipt c=solve(p,n,stride,guess,seed.data(),1);
 exchangeMaps();
 assert(c.it<=1&&c.moves<=c.it);
 if(!c.moves)assert(seed==Map<const Matrix4f>(guess));
 else assert(c.hits>=250&&c.end<=c.start);
 Receipt m=solve(p,n,stride,seed.data(),out,34);
 assert(m.it<=34&&m.end<=m.start);
 Quaternionf q(seed.topLeftCorner<3,3>());
 trace<<c.it<<','<<c.moves<<','<<c.start<<','<<c.end<<','<<c.hits<<','<<c.ms<<','<<m.it<<','<<m.start<<','<<m.end<<','<<m.ms;
 for(int k=0;k<3;k++)trace<<','<<seed(k,3);
 for(int k=0;k<4;k++)trace<<','<<q.coeffs()[k];
 trace<<'\n';
 m.it+=c.it;m.moves+=c.moves;m.queries+=c.queries;m.ms+=c.ms;
 return m;
}
