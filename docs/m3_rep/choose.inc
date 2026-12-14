struct Swap {
 size_t slot,first,other;
 double before,after;
};
inline double response(const Voxel* v, const Point& x, const Point& d,double inv){
 if(!v||!v->observed_)return -1.;
 const Point local=v->T_C_W_*x;
 double h,u,w;SupportCounts support;
 if(!observedSample(v,local.x()*inv,local.y()*inv,h,u,w,support)||
    support.missing_u||support.missing_v)return -1.;
 Point axis=v->T_C_W_.linear()*d;
 double g=-inv*(axis.x()*u+axis.y()*w);
 return g*g;
}
inline void replaceOrdinary(const BIEVRMap& map,const Transform& seed,const Pointcloud& pool,
 Pointcloud& coarse,const std::vector<VoxelHashIdx>& sorted,const std::vector<VoxelScore>& slots,
 size_t offset,const Point& axis,size_t frame,char mode){
 if(!axis.allFinite()||fabs(axis.norm()-1)>1e-6)throw std::runtime_error("invalid direction");
 std::vector<Swap> pairs;
 pairs.reserve(coarse.size());
 size_t better=0, queries=0;
 for(size_t i=0;i<coarse.size();++i){
  const auto &entry=slots[offset+i];
  auto start=std::lower_bound(sorted.begin(),sorted.end(),entry.hash,
    [](const VoxelHashIdx& e,size_t k){return e.hash<k;});
  if(start==sorted.end()||start->idx!=entry.idx)throw std::runtime_error("source identity");
  double far=0;size_t alt=entry.idx;
  for(auto j=start+1;j!=sorted.end()&&j->hash==entry.hash;++j){
   double r=(pool[j->idx]-pool[entry.idx]).squaredNorm();
   if(r>far){far=r;alt=j->idx;}
  }
  if(far==0)continue;
  ++queries;
  const auto *v=map.getVoxel(entry.hash);
  const Point x=seed*pool[entry.idx],y=seed*pool[alt];
  if(((x/map.voxel_size).array().floor()!=(y/map.voxel_size).array().floor()).any())
    throw std::runtime_error("different physical cells");
  double a=response(v,x,axis,map.inv_px_size),b=response(v,y,axis,map.inv_px_size);
  if(!(a>=0&&b>=0))continue;
  pairs.push_back({i,entry.idx,alt,a,b}); better+=b>a;
 }
 if(mode=='B'){
  std::mt19937 rng(7);std::shuffle(pairs.begin(),pairs.end(),rng);
 }
 size_t changed=0;
 double pre=0,post=0;
 for(const auto& a:pairs){
  if(mode=='B'?changed>=better:a.after<=a.before)continue;
  coarse[a.slot]=pool[a.other];++changed;pre+=a.before;post+=a.after;
  if(std::getenv("REP_IDS")){
    static std::ofstream dst(std::getenv("REP_IDS"));
    dst<<frame<<','<<mode<<','<<a.first<<','<<a.other<<','<<a.before<<','<<a.after<<'\n';
  }
 }
 if(changed!=better)throw std::runtime_error("replacement budget");
 static std::ofstream log(std::getenv("REP_LOG"));
 log<<frame<<','<<mode<<','<<pool.size()<<','<<coarse.size()<<','<<queries<<','<<pairs.size()<<','<<changed<<','<<pre<<','<<post<<'\n';
}
