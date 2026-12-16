#pragma once
#include "budget.hpp"
namespace balance {
using half64::U;
inline std::vector<unsigned> raw;
inline int floor10(int x){return x/10-(x%10<0);}
inline int parent(unsigned key){
 auto axis=[](unsigned k){int a=floor10(int(k%804)-401)+41;assert(a>=0&&a<82);return a;};
 return axis(key)+82*(axis(key/804)+82*axis(key/(804*804)));
}
inline U cellrank(unsigned s,unsigned f,int c){
 return half64::mix((U(1)<<63)^(U(s)<<56)^(U(f)<<32)^U(c));
}
struct Pick{std::vector<int> ids;U digest=0;int cells=0,odd=0,up=0;};
struct Bucket{int n=0,start=0,cursor=0;bool up=false;};
struct Item{U h;int i;bool operator<(const Item&o)const{return h<o.h;}};
inline Pick select(int n,unsigned seed,unsigned frame){
 assert(raw.size()==size_t(n));
 static std::vector<Bucket> map(82*82*82);
 std::vector<int> used,keys(n);
 std::vector<Item> odds,items(n);
 for(int i=0;i<n;i++){
  int c=keys[i]=parent(raw[i]);
  if(map[c].n++==0)used.push_back(c);
 }
 int start=0;
 for(int c:used){
  auto& b=map[c];b.start=b.cursor=start;start+=b.n;
  if(b.n%2)odds.push_back({cellrank(seed,frame,c),c});
 }
 const int extras=odds.size()/2;
 if(extras)std::nth_element(odds.begin(),odds.begin()+extras,odds.end());
 for(int j=0;j<extras;j++)map[odds[j].i].up=true;
 for(int i=0;i<n;i++)items[map[keys[i]].cursor++]={half64::rank(seed,frame,i),i};
 std::vector<unsigned char> mark(n);
 Pick r;r.cells=used.size();r.odd=odds.size();r.up=extras;r.ids.reserve(n/2);
 for(int c:used){
  auto& b=map[c];int k=b.n/2+b.up;
  assert(b.cursor==b.start+b.n&&std::abs(2*k-b.n)<=1);
  auto first=items.begin()+b.start;
  if(k&&k<b.n)std::nth_element(first,first+k,first+b.n);
  for(int j=0;j<k;j++)mark[first[j].i]=1;
  b=Bucket{};
 }
 for(int i=0;i<n;i++)if(mark[i]){
  r.ids.push_back(i);r.digest=(r.digest^U(i+1))*1099511628211ULL;
 }
 assert(r.ids.size()==size_t(n/2));return r;
}
}
