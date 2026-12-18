#include "bound.hpp"
#include <cassert>
#include <string_view>
using namespace bievr;
int main(){
  Trial t;
  t.y0=3;t.yi=2;t.pred=1;
  for(int i=0;i<19;++i)t.add(.001,.001);
  t.add(0,-1);
  assert(t.enough(20)&&!t.enough(21)&&t.common==19&&t.penalty==cap);
  assert(std::string_view(t.decision(20))=="accept");
  t.yi=3;assert(std::string_view(t.decision(20))=="objective");
  t.yi=1;t.add(.001,.002);t.add(-1,0);
  assert(t.coarse_gain()<0 && t.recovery==cap && std::string_view(t.decision(22))=="intersection");
  t.pred=NAN;assert(std::string_view(t.decision(22))=="model");
  Trial a;
  for(int i=0;i<635;i++)a.add(.5*.003*.003,0);
  a.add(0,-1);
  assert(a.enough(636)&&a.shared>0&&a.coarse_gain()<0);
}
