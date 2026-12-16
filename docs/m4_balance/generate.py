from pathlib import Path
root=Path('../../run/build')
def patch(file,edits):
 p=root/file;s=p.read_text()
 for a,b in edits:
  assert s.count(a)==1,a
  s=s.replace(a,b)
 p.write_text(s)
patch('causal.cpp',[('#include "motion.hpp"','#include "motion.hpp"\n#include "balance.hpp"'),(' for(int j=0;j<n;){',' balance::raw.clear();balance::raw.reserve(n);\n for(int j=0;j<n;){'),('float count=j-start;', 'balance::raw.push_back(bins[start].key);float count=j-start;')])
patch('kernel.cpp',[('#include "budget.hpp"','#include "balance.hpp"'),('half64::select(n,seed64,frame64,mask,prefer64)','balance::select(n,seed64,frame64)'),('pick.region','pick.cells'),('pick.kept','pick.odd'),('pick.added','pick.up'),('region,kept,added','cells,odd,extras')])
