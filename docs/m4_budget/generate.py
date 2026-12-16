from pathlib import Path
p=Path('../../run/build/kernel.cpp')
s=p.read_text()
def change(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
change('void build8(','''#include "budget.hpp"
static std::ofstream record64;
static unsigned frame64=0,seed64;
static bool prefer64;
Receipt run64(const float*p,int n,int stride,const float*guess,float*out,const std::vector<unsigned char>& mask,double begin){
 auto pick=half64::select(n,seed64,frame64,mask,prefer64);
 std::vector<float> cloud(3*pick.ids.size());
 int j=0;
 for(int i:pick.ids){std::copy_n(p+i*stride,3,cloud.data()+j);j+=3;}
 double dt=1000*(omp_get_wtime()-begin);
 auto result=solve(cloud.data(),int(pick.ids.size()),3,guess,out);
 record64<<frame64++<<','<<n<<','<<pick.ids.size()<<','<<pick.region<<','<<pick.kept<<','<<pick.added<<','<<pick.digest<<','<<dt<<','<<result.ms<<'\\n';
 return result;
}
void build8(''')
change(' enabled=split', ''' record64.open(std::string(path)+"/budget.csv");
 record64<<"index64,source,used,region,kept,added,id_hash,budget_ms,solver_ms\\n"<<std::setprecision(16);
 seed64=std::stoul(std::getenv("POINT_SEED"));
 prefer64=std::string(std::getenv("PRIORITY"))=="yes";
 enabled=split''')
change('if(!enabled)return solve(p,n,stride,guess,out);','if(!enabled)return run64(p,n,stride,guess,out,{},omp_get_wtime());')
change('std::vector<int> seen,pool,use;', 'std::vector<int> seen,pool,use,owner(n,-1);')
change('int id=&c-table.data();','int id=&c-table.data();owner[i]=id;')
change('auto result=solve(p,n,stride,guess,out);','''double begin=omp_get_wtime();
 std::vector<unsigned char> mask;
 if(!active.empty()){
  mask.resize(n);
  for(int i=0;i<n;i++)mask[i]=owner[i]>=0&&table[owner[i]].num>1;
 }
 auto result=run64(p,n,stride,guess,out,mask,begin);''')
p.write_text(s)
