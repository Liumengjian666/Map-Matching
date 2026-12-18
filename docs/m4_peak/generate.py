from pathlib import Path
s=Path('/home/jian/m4_geo_ws/docs/m4_geo/../m4_r9/mix9.cpp').read_text()
def change(a,b):
 global s
 assert s.count(a)==1
 s=s.replace(a,b)
change('void build8(','void buildBase(')
change('Receipt align8(','Receipt solve(')
change('void center9(','''struct Plane{V mu,n;double sigma;};
std::map<Key,Plane> parents,children9;
void center9(''')
change(' V d=raw.cwiseMax', ''' if(raw[1]>=2*raw[0]&&raw[1]-raw[0]>1e-12){
   auto &index=id<0?parents:children9;
   index[id<0?g:key(2*v.v.mu)]={v.v.mu,eig.eigenvectors().col(0),sqrt(std::max(0.,raw[0]))};
 }
 V d=raw.cwiseMax''')
Path('../../run/build/kernel.cpp').write_text('#include <filesystem>\n'+s+Path('geometry.inc').read_text())
