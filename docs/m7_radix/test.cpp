#include <algorithm>
#include <cassert>
#include <iostream>
#include <random>
struct Bin63{unsigned key,i;};
#include "radix.hpp"
int main(){
 std::mt19937 rng(7);
 for(unsigned n:{0u,1u,200000u,3u,4095u}){
  std::vector<Bin63> v;
  for(unsigned i=0;i<n;i++)v.push_back({unsigned(rng()%(804u*804*804)),i});
  for(unsigned k:{0u,32767u,32768u,804u*804*804-1,(1u<<30)-1,0u,32768u})
   for(int j=0;j<9;j++)v.push_back({k,unsigned(v.size())});
  auto a=v;std::stable_sort(a.begin(),a.end(),[](auto x,auto y){return x.key<y.key;});
  r86::sortKeys(v);
  for(size_t i=0;i<a.size();i++)assert(v[i].key==a[i].key&&v[i].i==a[i].i);
 }
 std::vector<Bin63> v{{1u<<30,0}};
 try{r86::sortKeys(v);return 1;}catch(const std::out_of_range&){}
 std::cout<<"stable key order, boundaries, scratch reuse and overflow PASS\n";
}
