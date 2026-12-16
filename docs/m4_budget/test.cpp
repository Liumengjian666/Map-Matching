#include "budget.hpp"
#include <numeric>
#include <iostream>
int main(){
 int tests=0;
 for(int n:{2,3,7,8,101,1024,81031})for(int m:{0,1,n/2,n/2+1,n})for(int seed:{7,19,31})for(bool p:{false,true}){
  std::vector<unsigned char> mask(n);std::fill_n(mask.begin(),m,1);
  auto r=half64::select(n,seed,33,mask,p);
  std::vector<int> v(n);std::iota(v.begin(),v.end(),0);
  std::sort(v.begin(),v.end(),[&](int i,int j){
   if(p&&mask[i]!=mask[j])return mask[i]>mask[j];
   return half64::rank(seed,33,i)<half64::rank(seed,33,j);
  });
  v.resize(n/2);std::sort(v.begin(),v.end());assert(v==r.ids);
  auto u=half64::select(n,seed,33,{},false);
  int added=0;for(int i:v)added+=!std::binary_search(u.ids.begin(),u.ids.end(),i);
  assert(r.added==added);tests++;
 }
 std::cout<<tests<<" reference sort, odd/even, fallback, overflow and paired identity checks PASS\n";
}
