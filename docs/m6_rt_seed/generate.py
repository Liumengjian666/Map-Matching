from pathlib import Path
s=Path('../m6_seed/seed.cpp').read_text()
t=Path('../m6_seed/field.inc').read_text()
s=s[:s.index('void buildRef')]+'''#include <unordered_map>
'''+s[s.index('namespace {'):]
s=s.replace('#include "field.inc"',Path('tiles.inc').read_text()+t[t.index('bool strictPeak'):])
s=s.replace('Scores half[2]={};','std::vector<float> buf(size_t(K)*width*width,0.f);\n Scores half[2]={};').replace('field.patch(x)','field.patch(x,buf.data()+size_t(j)*width*width)')
s=s[:s.index('void build8(')]+'''void initSeed(const float*p,int n,int stride,const char*path){
'''+s[s.index(' enabled=std::getenv'):]
s=s.replace('Receipt align8','void guide').replace('if(!enabled)return alignRef(p,n,stride,guess,out);','if(!enabled){std::copy_n(guess,16,out);return;}')
s=s.replace('auto result=alignRef(p,n,stride,local.data(),out);','std::copy_n(local.data(),16,out);').replace(' return result;','')
s=s.replace(' logSeed.open',' std::ofstream(std::string(path)+"/tiles")<<field.tiles.size()<<" "<<field.tiles.size()*sizeof(Field::Tile)<<"\\n";\n logSeed.open')
Path('../../run/build/guide.cpp').write_text(s)
