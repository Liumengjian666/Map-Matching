#include <filesystem>
#define build8 makeLayer
#define align8 unusedAlign
#define check8 checkLayer
#include "../m4_r9/mix9.cpp"
#undef build8
#undef align8
#undef check8
namespace {
std::vector<Cell> alt;
std::vector<Leaf> altLeaves;
std::ofstream record;
void swapLayer(){table.swap(alt);leaves.swap(altLeaves);}
std::vector<int> heldIndices(int n){
 int k=std::min(n,1024),m=n-k,h=std::min(1024,m);
 std::vector<int> indices;
 indices.reserve(h);
 int removed=0;
 for(int j=0;j<h;j++){
  int rank=(2LL*j+1)*m/(2*h);
  while(removed<k&&(2LL*removed+1)*n/(2*k)<=rank+removed)++removed;
  indices.push_back(rank+removed);
 }
 return indices;
}
struct TestLoss {
 int common=0,nearA=0,nearB=0,both=0;
 double allA=0,allB=0,sharedA=0,sharedB=0;
 bool pass()const{return common>=250&&allB<allA&&sharedB<sharedA;}
 void add(const Sum& a,const Sum& b){
  allA+=a.cost;allB+=b.cost;
  if(!a.hits||!b.hits)return;
  ++common;sharedA+=a.cost;sharedB+=b.cost;
  bool x=a.fine&&a.fmass>0,y=b.fine&&b.fmass>0;
  nearA+=x;nearB+=y;both+=x&&y;
 }
 void print(std::ostream& os)const{
  os<<','<<common<<','<<allA<<','<<allB<<','<<sharedA<<','<<sharedB<<','<<pass();
 }
};
TestLoss scoreLayer(const float*p,int stride,const std::vector<int>& ids,const T& pred,const T& trial){
 TestLoss loss;
 for(int i:ids){
  Sum a,b;
  V r=pred.topLeftCorner<3,3>()*readp(p+i*stride);
  a.add(r,pred.topRightCorner<3,1>());
  b.add(r,trial.topRightCorner<3,1>());
  loss.add(a,b);
 }
 return loss;
}
}
void initValidation(const float*p,int n,int stride,const char*dir){
 assert(!getenv("R9_LEGACY")&&!getenv("R9_AUDIT"));
 for(const char* name:{"coarse","mixed"}){
  auto path=std::filesystem::path(dir)/name;
  std::filesystem::create_directories(path);
  bool mixed=path.filename()=="mixed";
  makeLayer(p,n,stride,mixed,path.c_str());
  if(!mixed)swapLayer();
 }
 record.open(std::string(dir)+"/validation.csv");
 record<<"proposed,held";
 for(auto tag:{"mixed","coarse"})for(auto field:{"common","all_before","all_after","shared_before","shared_after","pass"})
   record<<','<<tag<<'_'<<field;
 record<<",fine_before,fine_after,fine_both,accepted,verify_ms\n"<<std::setprecision(17);
}
bool validateSeed(bool proposed,const float*p,int n,int stride,const float*guess,const float*candidate){
 double start=omp_get_wtime();
 TestLoss a,b;int count=0;
 if(proposed){
  auto ids=heldIndices(n);count=ids.size();
  T x=Map<const Matrix4f>(guess).cast<double>(),y=Map<const Matrix4f>(candidate).cast<double>();
  assert((x.leftCols<3>()==y.leftCols<3>()));
  a=scoreLayer(p,stride,ids,x,y);
  swapLayer();b=scoreLayer(p,stride,ids,x,y);swapLayer();
 }
 bool ok=a.pass()&&b.pass()&&a.nearA&&a.nearB;
 double ms=1000*(omp_get_wtime()-start);
 record<<proposed<<','<<count;a.print(record);b.print(record);
 record<<','<<a.nearA<<','<<a.nearB<<','<<a.both<<','<<ok<<','<<ms<<'\n';
 return ok;
}
