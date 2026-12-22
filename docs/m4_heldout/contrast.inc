extern std::vector<float> probes87;
extern double probe_ms87;
extern unsigned long long probe_hash87;
struct Margins { int n=0; double sum[2][2]={}; };
bool evidence(const V& x,int id,double* logs,bool check){
 double den[2]={.55,.55};
 bool hit[2]={};
 for(int k=0;k<7;k++){
  auto v=key(x);if(k)v[(k-1)/2]+=k%2?1:-1;
  const auto &c=cell(v);
  bool target=&c==&table[id];
  for(int scale=0;scale<2;scale++){
   const auto &lset=(scale&&target)?nodes[id].fine:c;
   for(int j=0;j<lset.num;j++){
    const auto &l=leaves[lset.begin+j];
    V e=x-l.mu;
    hit[scale]|=target&&e.squaredNorm()<=3*l.h*l.h;
    den[scale]+=l.alpha*std::exp(-.5*std::max(0.,e.dot(l.Q*e)));
   }
  }
 }
 for(int s=0;s<2;s++){
  logs[s]=std::log(den[s]);
  if(check){
   if(s)table[id]=nodes[id].fine;
   Sum z;z.add(V::Zero(),x);table[id]=nodes[id].coarse;
   assert(std::abs(z.cost+logs[s])<1e-10);
  }
 }
 return hit[0]&&hit[1];
}
unsigned long long digest(const std::vector<int>& ids){
 unsigned long long h=0;
 for(int id:ids)h=(h^hashed(nodes[id].coarse.key,7))*1099511628211ULL;
 return h;
}
