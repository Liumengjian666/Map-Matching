from pathlib import Path
b=Path('../../run/build')
s=(b/'balance.hpp').read_text()
(b/'paired.hpp').write_text((s[:s.index('  if(k&&k')]+Path('../m1_centroid/pick.inc').read_text()+s[s.index('  b=Bucket'):]).replace('namespace balance','namespace paired'))
f=b/'causal.cpp'
s=f.read_text().replace('#include "balance.hpp"','#include "balance.hpp"\n#include "paired.hpp"\n#include <cstring>')
loop=s[s.index(' Cloud::Ptr scan(new Cloud)',s.index(' auto pick=balance::select')):s.index(' const auto finished=',s.index(' auto pick=balance::select'))]
assert loop.count('pick.ids')==3
s=s.replace('auto pick=balance::select(balance::raw.size(),seed,frame);','balance::Pick pick; // fast all: no selection or ID array')
s=s.replace(loop,loop.replace('pick.ids.size()','balance::raw.size()').replace('k=pick.ids[j]','k=j'))
s=s.replace('auto old=balance::select(all->size(),seed,frame);','').replace('keys==balance::raw&&old.ids==pick.ids','keys==balance::raw&&all->size()==scan->size()').replace('j<pick.ids.size()','j<scan->size()').replace('(*all)[old.ids[j]]','(*all)[j]')
i=s.index('  auto keys=balance::raw;')
s=s[:i]+'''
  if(std::getenv("REPLAY85")){
   paired::raw=balance::raw;
   for(unsigned u:{7u,19u,31u}){
    auto verify=[&](const auto &pick,char method){
     auto full=scan;
     need(pick.ids.size()==balance::raw.size()/2,"budget");
     '''+loop+'''
     for(size_t j=0;j<pick.ids.size();j++){
      int ix=pick.ids[j];
      need(!j||pick.ids[j-1]<ix,"ordered");
      need(!std::memcmp(&(*full)[ix].x,&(*scan)[j].x,3*sizeof(float)),"bits");
     }
     std::cout<<"SUB "<<frame<<" "<<method<<u<<" "<<pick.ids.size()<<" "<<pick.digest<<std::endl;
    };
    verify(balance::select(balance::raw.size(),u,frame),'H');
    verify(half64::select(balance::raw.size(),u,frame,{},false),'U');
    verify(paired::select(balance::raw.size(),u,frame),'P');
   }
  }
''' + s[i:]
f.write_text(s)
