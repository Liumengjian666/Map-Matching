 std::map<int,Margins> votes;
 bool check=getenv("REPLAY85");
 if(ok){
  std::sort(pool.begin(),pool.end());
  for(size_t j=0;j<probes87.size();j+=3){
   V x=t.topLeftCorner<3,3>()*readp(probes87.data()+j)+t.topRightCorner<3,1>();
   if(!(x.cwiseAbs().maxCoeff()<1e9))continue;
   auto &c=cell(key(x));if(!c.num)continue;
   int id=&c-table.data();
   if(!std::binary_search(pool.begin(),pool.end(),id))continue;
   double logp[3][2];
   if(!evidence(x,id,logp[0],check)||!evidence(x-.5*d,id,logp[1],check)||!evidence(x+.5*d,id,logp[2],check))continue;
   auto &m=votes[id];++m.n;++projected;
   for(int l=0;l<2;l++)for(int side=0;side<2;side++)
    m.sum[l][side]+=logp[0][l]-logp[1+side][l];
  }
 }else d.setZero();
 pool.clear();
 for(const auto& kv:votes){
  pool.push_back(kv.first);
  const auto& m=kv.second;anchors+=m.n==1;
  bool better=true;
  for(int side=0;side<2;side++)
   better&=m.sum[1][side]>std::max(0.,m.sum[0][side]);
  if(better)use.push_back(kv.first);
 }
