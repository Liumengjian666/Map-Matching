#pragma once
#include <algorithm>
#include <random>
#include <numeric>
#include <cstdint>
#include <cmath>
#include <vector>
#include <stdexcept>
namespace pairs {
using U=uint64_t;
inline U spread(int x){
 if(x< -1048576||x>=1048576) throw std::range_error("Morton coordinate");
 U v=x+1048576;
 v=(v|(v<<32))&0x1f00000000ffffULL;
 v=(v|(v<<16))&0x1f0000ff0000ffULL;
 v=(v|(v<<8))&0x100f00f00f00f00fULL;
 v=(v|(v<<4))&0x10c30c30c30c30c3ULL;
 return (v|(v<<2))&0x1249249249249249ULL;
}
template<class Cloud>
std::vector<unsigned> take(const Cloud& input,unsigned dense,unsigned seed,unsigned frame,bool pcl,bool paired){
 unsigned n=input.size();
 std::mt19937_64 rng((U(seed)<<32)|frame);
 auto draw=[&](unsigned count){return std::uniform_int_distribution<unsigned>(0,count-1)(rng);};
 std::vector<unsigned char> selected(n);
 if(!paired){
  std::vector<unsigned> ids(n);
  std::iota(ids.begin(),ids.end(),0);
  for(unsigned i=0;i<n/2;++i){
   std::swap(ids[i],ids[i+draw(n-i)]);
   selected[ids[i]]=1;
  }
 }else{
  unsigned left=n;
  std::vector<std::pair<U,unsigned>> order;
  auto pool=[&](unsigned start,unsigned count){
   if(!count)return;
   order.clear();order.reserve(count);
   for(unsigned i=start;i<start+count;++i){
    U key=0;
    for(int j=0;j<3;++j){
     double x=input[i][j];
     double cell=std::floor(pcl?double(float(x)*10.f):x/.1);
     if(!(cell>=-1048576&&cell<1048576))throw std::range_error("source");
     key|=spread(int(cell))<<j;
    }
    order.emplace_back(key,i);
   }
   std::sort(order.begin(),order.end());
   unsigned first=(count%2)?draw(count):0;
   for(unsigned j=0;j+1<count;j+=2){
    unsigned k=first+j+(rng()&1);
    selected[order[k>=count?k-count:k].second]=1;
   }
   if(count%2){
    unsigned tail=order[first?first-1:count-1].second;
    if(left<n)selected[(rng()&1)?tail:left]=1;
    else left=tail;
   }
  };
  pool(0,dense);pool(dense,n-dense);
 }
 std::vector<unsigned> ids;
 ids.reserve(n/2);
 for(unsigned i=0;i<n;++i)if(selected[i])ids.push_back(i);
 if(ids.size()!=n/2)throw std::logic_error("budget");
 return ids;
}
}
