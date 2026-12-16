#pragma once
#include <algorithm>
#include <vector>
#include <cstdint>
#include <cassert>
namespace half64 {
using U=std::uint64_t;
inline U mix(U x){
 x+=0x9e3779b97f4a7c15ULL;
 x=(x^(x>>30))*0xbf58476d1ce4e5b9ULL;
 x=(x^(x>>27))*0x94d049bb133111ebULL;
 return x^(x>>31);
}
inline U rank(unsigned seed,unsigned frame,int i){return mix((U(seed)<<56)^(U(frame)<<32)^U(i));}
struct Pick {
 std::vector<int> ids;
 U digest=0;
 int region=0,kept=0,added=0;
};
inline Pick select(int n,unsigned seed,unsigned frame,const std::vector<unsigned char>& mask,bool priority){
 assert(n>1 && (mask.empty()||mask.size()==size_t(n)));
 Pick r;int k=n/2;r.ids.reserve(k);
 std::vector<U> values(n);
 for(int i=0;i<n;i++)values[i]=rank(seed,frame,i);
 std::nth_element(values.begin(),values.begin()+k,values.end());
 const U uniform=values[k];
 U cut=uniform;
 if(!mask.empty()){
  r.region=std::count(mask.begin(),mask.end(),1);
  if(priority&&r.region>0&&r.region!=k){
   int j=0;
   for(int i=0;i<n;i++)if(bool(mask[i])==(r.region>k))values[j++]=rank(seed,frame,i);
   int wanted=r.region>k?k:k-r.region;
   std::nth_element(values.begin(),values.begin()+wanted,values.begin()+j);cut=values[wanted];
  }
 }
 for(int i=0;i<n;i++){
  U h=rank(seed,frame,i);bool special=!mask.empty()&&mask[i];
  bool take=!priority?h<uniform:(r.region>=k?special&&(r.region==k||h<cut):special||h<cut);
  if(take){
   r.ids.push_back(i);r.kept+=special;r.added+=h>=uniform;
   r.digest=(r.digest^U(i+1))*1099511628211ULL;
  }
 }
 assert(r.ids.size()==size_t(k)&&(!priority||r.kept==std::min(k,r.region)));
 return r;
}
}
