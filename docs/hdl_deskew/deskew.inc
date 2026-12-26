#include "motion.hpp"
struct PointTime63{unsigned id;float dt;};
static_assert(sizeof(PointTime63)==8);
struct Bin63{unsigned key,i;};
Cloud::Ptr correct63(Cloud::Ptr raw,fs::path side,const Eigen::VectorXf& state,
                     const Eigen::Vector3d& w,std::ostream& log,uint64_t ns,uint64_t last,bool test){
 const auto begin63=Clock::now();
 const int n=raw->size();
 std::vector<PointTime63> times(n);
 std::ifstream in(side,std::ios::binary);
 need(n>0&&bool(in.read((char*)times.data(),8*n))&&in.peek()==EOF,"point times");
 Eigen::Quaterniond q(state[6],state[7],state[8],state[9]);
 rt63::Motion m{q.normalized().conjugate()*state.segment<3>(3).cast<double>(),w-state.segment<3>(13).cast<double>()};
 std::vector<Bin63> bins;bins.reserve(n);
 auto key=[](float x){return unsigned(int(std::floor(x*10.f))+401);};
 float lo=0,hi=0;
 for(int i=0;i<n;i++){
  const auto& p=(*raw)[i];
  bins.push_back({key(p.x)+804*(key(p.y)+804*key(p.z)),unsigned(i)});
  float t=times[i].dt;
  need(std::abs(t)<.1f&&(!i||times[i].id>times[i-1].id),"timing/id");
  lo=std::min(lo,t);hi=std::max(hi,t);
 }
 std::sort(bins.begin(),bins.end(),[](Bin63 a,Bin63 b){return a.key<b.key;});
 Cloud::Ptr scan(new Cloud);scan->reserve(n);
 Cloud::Ptr original;if(test)original=downsample(raw);
 std::vector<Eigen::Vector3f,Eigen::aligned_allocator<Eigen::Vector3f>> moved(n);
 double worst=-1;double sum=0,peak=0;
 #pragma omp parallel for num_threads(8) schedule(static) reduction(+:sum) reduction(max:peak)
 for(int i=0;i<n;i++){
  rt63::Vec p=(*raw)[i].getVector3fMap().cast<double>();
  rt63::Vec y=m.apply(p,times[i].dt);
  moved[i]=y.cast<float>();
  const double delta=(y-p).norm();sum+=delta;peak=std::max(peak,delta);
 }
 for(int j=0;j<n;){
  int start=j; Eigen::Vector3f xyz=Eigen::Vector3f::Zero(),old=Eigen::Vector3f::Zero();float intensity=0;
  do{
   unsigned i=bins[j].i; xyz+=moved[i];intensity+=(*raw)[i].intensity;
   if(test)old+=(*raw)[i].getVector3fMap();
   ++j;
  }while(j<n&&bins[j].key==bins[start].key);
  float count=j-start;
  if(test)need(scan->size()<original->size()&&(old/count-(*original)[scan->size()].getVector3fMap()).norm()<1e-4,"PCL origin");
  if(test)worst=std::max(worst,double((old/count-(*original)[scan->size()].getVector3fMap()).norm()));
  Point p;p.getVector3fMap()=xyz/count;p.intensity=intensity/count;scan->push_back(p);
 }
 if(test)need(scan->size()==original->size(),"PCL size");
 log<<ns<<','<<n<<','<<ns-last<<','<<lo<<','<<hi<<','<<m.v.norm()<<','<<m.w.norm()<<','<<sum/n<<','<<peak<<','<<elapsed(begin63)*1000<<','<<worst<<'\n';
 return scan;
}
