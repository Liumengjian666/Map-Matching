#pragma once
#include <array>
#include <stdexcept>
#include <vector>
namespace r86 {
// 804^3 < 2^30. Per-process workspace for the serial scan driver.
inline void sortKeys(std::vector<Bin63>& v){
 constexpr unsigned width=15, count=1u<<width, mask=count-1;
 static_assert(804u*804*804 < (1u<<30));
 static std::array<unsigned,count> low,high;
 static std::vector<Bin63> scratch;
 scratch.resize(v.size());
 low.fill(0);high.fill(0);
 for(auto x:v){
  if(x.key>=(1u<<30))throw std::out_of_range("key");
  ++low[x.key&mask];++high[x.key>>width];
 }
 unsigned l=0,h=0;
 for(unsigned i=0;i<count;i++){
  auto a=low[i],b=high[i];low[i]=l;high[i]=h;l+=a;h+=b;
 }
 for(auto x:v)scratch[low[x.key&mask]++]=x;
 for(auto x:scratch)v[high[x.key>>width]++]=x;
}
}
