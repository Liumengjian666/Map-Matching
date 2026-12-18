#include "pairs.hpp"
#include <array>
#include <iostream>
#include <cassert>
int main(){
 for(int i=-1048576;i<1048576;i+=257){
  uint64_t ref=0;
  for(int b=0;b<21;b++)ref|=uint64_t(((i+1048576)>>b)&1)<<(3*b);
  assert(pairs::spread(i)==ref);
 }
 using V=std::array<double,3>;
 double err=0;
 for(unsigned m=0;m<=5;m++)for(unsigned k=0;k<=5;k++){
  std::vector<V> a(m+k);
  for(int i=0;i<int(a.size());i++)a[i]={-.1*i,.1*(i%3),0};
  std::vector<int> counts(m+k);
  for(unsigned f=0;f<20000;f++){
   auto v=pairs::take(a,m,7,f,f%2,true);
   assert(v.size()==a.size()/2&&std::is_sorted(v.begin(),v.end()));
   auto n=std::lower_bound(v.begin(),v.end(),m)-v.begin();
   assert(std::abs(2*int(n)-int(m))<=1&&std::abs(2*int(v.size()-n)-int(k))<=1);
   for(auto j:v)counts.at(j)++;
  }
  for(unsigned j=0;j<m+k;j++){
   int size=j<m?m:k;
   double expected=.5-((m+k)%2&&size%2?.5/size:0);
   err=std::max(err,std::abs(counts[j]/20000.-expected));
  }
 }
 std::cout<<"max marginal probability difference "<<err<<"\n";
 assert(err<.025);
}
