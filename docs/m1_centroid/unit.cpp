#include <cmath>
#include <map>
#include <iostream>
#include "balance.hpp"
#include "control.hpp"
int main(){
 using namespace balance;
 for(int i=-401;i<=400;++i)assert(floor10(i)==std::floor(i/10.));
 for(int n:{1,2,3,5,17,110,999,1000,85000})for(unsigned seed:{7,19,31}){
  raw.clear();
  for(int i=0;i<n;i++)raw.push_back(401+i%10+804*(401+i/10%10+804*(401+i/100)));
  control::raw=raw;
  auto a=select(n,seed,1).ids,b=control::select(n,seed,1).ids;
  assert(a.size()==n/2&&a==select(n,seed,1).ids);
  std::map<int,int> delta;
  for(int i:a)++delta[parent(raw.at(i))];
  for(int i:b)--delta[parent(raw.at(i))];
  for(auto x:delta)assert(x.second==0);
 }
 raw={401,402,403,404};
 auto a=select(4,7,1).ids;
 assert(a[0]+a[1]==3);
 std::cout<<"PASS 27 quota tests, floor and exact cancellation\n";
}
