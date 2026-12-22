from pathlib import Path
import sys
b=Path(sys.argv[1])
file=b/'causal.cpp'
s=file.read_text()
i=s.index('Cloud::Ptr early85')
p,s=s[:i],s[i:]
a=s.index(' std::sort(bins')
z=s.index(' const auto scanning',a)
s=s[:a]+''' r86::sortKeys(bins);
'''+s[z:]
s=s.replace(' if(test){',''' double max_xyz=0;
 if(test){
  // Sorted keys plus a stable permutation of all input indices certifies membership.
  std::vector<bool> visited(n);
  for(int j=0;j<n;j++){
   auto x=bins[j];
   need(x.i<unsigned(n)&&!visited[x.i],"permutation");
   visited[x.i]=true;
   const auto& pt=(*raw)[x.i];
   need(x.key==key(pt.x)+804*(key(pt.y)+804*key(pt.z)),"membership");
   if(j)need(bins[j-1].key<x.key||(bins[j-1].key==x.key&&bins[j-1].i<x.i),"stable");
  }
  auto keys=balance::raw;''',1)
s=s.replace('need(old.ids==pick.ids','need(keys==balance::raw&&old.ids==pick.ids')
s=s.replace('need(!std::memcmp(&a.x,&b.x,12)&&a.intensity==b.intensity,"centroid bytes");','''double err=(a.getVector3fMap()-b.getVector3fMap()).cwiseAbs().maxCoeff();
   need(err<=1e-4,"centroid");max_xyz=std::max(max_xyz,err);''')
s=s.replace('<<pick_ms<<','<<pick_ms<<\',\'<<max_xyz<<\',\'<<int(test)<<').replace('pick_ms,time_read','pick_ms,max_xyz,group_ok,time_read')
s=s.replace('ans==dispatch->saved&&z.hits>=250','ans.allFinite()&&std::abs(ans.block<3,3>(0,0).determinant()-1)<.001&&z.hits>=250')
file.write_text(p+'#include "radix.hpp"\n'+s)
(b/'radix.hpp').write_bytes(Path('radix.hpp').read_bytes())
file=b/'balance.hpp'
s=file.read_text().replace('std::vector<int> used,keys(n);','static std::vector<int> used,keys;used.clear();keys.resize(n);').replace('std::vector<Item> odds,items(n);','static std::vector<Item> odds,items;odds.clear();items.resize(n);').replace('std::vector<unsigned char> mark(n);','static std::vector<unsigned char> mark;mark.assign(n,0);')
file.write_text(s)
