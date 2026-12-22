 const auto probe_start=Clock::now();
 probes87.clear();probe_hash87=0;
 int L=balance::raw.size()-pick.ids.size(),M87=std::min(1024,L);
 int u87=0,j87=0,q87=0;
 for(int k=0;k<int(balance::raw.size());k++){
  if(q87<int(pick.ids.size())&&pick.ids[q87]==k){++q87;continue;}
  if(j87<M87 && u87==(2LL*j87+1)*L/(2*M87)){
   Eigen::Vector3f xyz=Eigen::Vector3f::Zero();
   for(int a=starts[k];a<starts[k+1];a++){
    unsigned i=bins[a].i;
    rt63::Vec p=(*raw)[i].getVector3fMap().cast<double>();
    xyz+=m.apply(p,times[i].dt).cast<float>();
   }
   xyz/=float(starts[k+1]-starts[k]);
   for(int j=0;j<3;j++)probes87.push_back(xyz[j]);
   probe_hash87=(probe_hash87^(k+1))*1099511628211ULL;
   ++j87;
  }
  ++u87;
 }
 need(q87==int(pick.ids.size())&&j87==M87&&u87==L,"disjoint probes");
 probe_ms87=1000*elapsed(probe_start);
