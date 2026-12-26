from pathlib import Path
b=Path('../../run/build')
f=b/'balance.hpp'
s=f.read_text()
(b/'control.hpp').write_text(s.replace('namespace balance','namespace control'))
f.write_text('#include <array>\n'+s[:s.index('  if(k&&k')] +Path('pick.inc').read_text()+s[s.index('  b=Bucket'):])
f=b/'causal.cpp'
s=f.read_text().replace('#include "balance.hpp"','#include "balance.hpp"\n#include "control.hpp"\n#include <map>')
i=s.index('  for(size_t j=0;j<pick.ids.size();j++){',s.index('"ordered groups"'))
f.write_text(s[:i]+Path('audit.inc').read_text()+s[i:])
