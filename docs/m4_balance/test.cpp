#include <cmath>
#include <iostream>
#include <map>
#include "balance.hpp"
int main(){
 using namespace balance;
 for(int i=-401;i<=400;i++)assert(floor10(i)==std::floor(i/10.0));
 int checks=0;
 for(unsigned seed:{7,19,31})for(int n:{1,2,3,19,100,1001,85000})for(int spread:{1,7,500}){
  raw.clear();std::map<int,std::vector<Item>> cells;
  for(int i=0;i<n;i++){
   int x=(i%spread)-251,y=(i/100)%650-355,z=i%9-10;
   unsigned key=x+401+804*(y+401+804*(z+401));raw.push_back(key);
   int c=int(floor(x/10.))+41+82*(int(floor(y/10.))+41+82*(int(floor(z/10.))+41));
   assert(parent(key)==c);cells[c].push_back({half64::rank(seed,5,i),i});
  }
  std::vector<Item> odd;
  for(auto &kv:cells)if(kv.second.size()%2)odd.push_back({cellrank(seed,5,kv.first),kv.first});
  std::sort(odd.begin(),odd.end());std::map<int,int> plus;
  for(size_t j=0;j<odd.size()/2;j++)plus[odd[j].i]=1;
  std::vector<int> ref;
  for(auto&kv:cells){
   auto& v=kv.second;std::sort(v.begin(),v.end());
   for(size_t j=0;j<v.size()/2+plus[kv.first];j++)ref.push_back(v[j].i);
  }
  std::sort(ref.begin(),ref.end());assert(ref==select(n,seed,5).ids);checks++;
 }
 std::cout<<"floor 802 cases and reference quota+ordering "<<checks<<" cases PASS\n";
}
