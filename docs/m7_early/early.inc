 static std::vector<int> starts;
 starts.clear();starts.reserve(n+1);
 balance::raw.clear();balance::raw.reserve(n);
 for(int j=0;j<n;j++)if(!j||bins[j].key!=bins[j-1].key){
  starts.push_back(j);balance::raw.push_back(bins[j].key);
 }
 starts.push_back(n);
 const auto before=Clock::now();
 auto pick=balance::select(balance::raw.size(),seed,frame);
 double pick_ms=1000*elapsed(before);
 Cloud::Ptr scan(new Cloud);scan->resize(pick.ids.size());
 int compensated=0;
 #pragma omp parallel for num_threads(8) schedule(static) reduction(+:compensated)
 for(int j=0;j<int(pick.ids.size());j++){
  int k=pick.ids[j],first=starts[k],end=starts[k+1];
  Eigen::Vector3f xyz=Eigen::Vector3f::Zero();float intensity=0;
  for(int a=first;a<end;a++){
   unsigned i=bins[a].i;
   rt63::Vec p=(*raw)[i].getVector3fMap().cast<double>();
   rt63::Vec y=m.apply(p,times[i].dt);
   Eigen::Vector3f moved=y.cast<float>();
   xyz+=moved;intensity+=(*raw)[i].intensity;
  }
  float count=end-first;compensated+=end-first;
  Point &p=(*scan)[j];p.getVector3fMap()=xyz/count;p.intensity=intensity/count;
 }
 if(test){
  std::ostringstream ignored;
  auto all=correct63(raw,side,state,w,ignored,ns,last,true);
  auto old=balance::select(all->size(),seed,frame);
  need(old.ids==pick.ids,"ordered groups");
  for(size_t j=0;j<pick.ids.size();j++){
   const auto& a=(*all)[old.ids[j]];const auto& b=(*scan)[j];
   need(!std::memcmp(&a.x,&b.x,12)&&a.intensity==b.intensity,"centroid bytes");
  }
 }
 log<<ns<<','<<n<<','<<ns-last<<','<<lo<<','<<hi<<','<<m.v.norm()<<','<<m.w.norm()<<','<<compensated<<','<<balance::raw.size()<<','<<pick.digest<<','<<pick_ms<<','<<elapsed(begin63)*1000<<'\n';
 return scan;
}
