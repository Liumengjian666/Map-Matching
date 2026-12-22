from pathlib import Path
s=(Path.home()/'m4_geo_ws/run/build/kernel.cpp').read_text()
s=s.replace('void build8(', 'static std::vector<Cell> mixed;\nvoid build8(')
s=s.replace(' enabled=split&&getenv("GEOMETRY");',' enabled=getenv("GATE89");split=true;')
s=s.replace('trace.open(std::string(path)', '''mixed=table;
 for(size_t i=0;i<mixed.size();++i)
  if(nodes[i].fine.num>1)mixed[i]=nodes[i].fine;
 trace.open(std::string(path)''')
s=s.replace('eligible,projected,anchors,selected,different,selection_ms','selection_ms')
s=s[:s.index(' if(ok){',s.index('Receipt align8('))]
s=s.replace('seen,pool,use','seen').replace('  if(u.fine.num>1)pool.push_back(id);','')
s+=''' if(!ok)d.setZero();
 if(ok)table.swap(mixed);
 trace<<seen.size()<<','<<count[0]<<','<<count[1]<<','<<ok<<','<<ratio<<','<<d.x()<<','<<d.y()<<','<<d.z()<<','<<1000*(omp_get_wtime()-start)<<'\\n';
 auto result=solve(p,n,stride,guess,out);
 if(ok)table.swap(mixed);
 return result;
}
'''
Path('../../run/build/kernel.cpp').write_text(s)
