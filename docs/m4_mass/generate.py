from pathlib import Path
b=Path('../../run/build')
s=(Path.home()/'m4_geo_ws/run/build/kernel.cpp').read_text()
def edit(x,y):
 global s
 assert s.count(x)==1,x
 s=s.replace(x,y)
edit('void add(V r,V t){','void add(V r,V t,double mass=1){')
edit('cost-=std::log(den);','cost-=mass*std::log(den);')
edit('q/=den;b/=den;', 'q/=den;b/=den;q*=mass;b*=mass;')
edit('stride*i),tr);','stride*i),tr,stride==4?p[i*stride+3]:1.);')
edit('Receipt align8(', 'Receipt align9(')
edit('void build8(', 'void build9(')
(b/'kernel.cpp').write_text(s+'\n'+Path('verify.inc').read_text())
s=Path('../m4_idt/adapter.cpp').read_text()
edit('static Compact index83;', 'double audit84(const float*,int,const float*);\nstatic Compact index83;')
edit('solver_ms,tx','solver_ms,total_weight,max_weight,fd,hits84,it84,tx')
edit('std::vector<size_t>& anchors){','std::vector<size_t>& anchors,std::vector<int>& mass){')
edit(' ids=std::move(informed_indices);',''' // Dense points represent themselves. A single anchor carries a whole ordinary cell.
 mass.resize(points_raw.size());
 for(size_t lo=0,hi;lo<voxel_entries.size();lo=hi){
  hi=lo+1;
  while(hi<voxel_entries.size()&&voxel_entries[hi].hash==voxel_entries[lo].hash)++hi;
  if(informed_voxels.contains(voxel_entries[lo].hash)){
   for(size_t j=lo;j<hi;j++)mass[voxel_entries[j].idx]=1;
  }else mass[voxel_entries[lo].idx]=hi-lo;
 }
 ids=std::move(informed_indices);''')
edit('random=arm=="Random"||(fixed&&getenv("OMIT_TANGENT"))','unit=fixed&&!getenv("OMIT_TANGENT")')
edit('uint64_t hash=0;', 'uint64_t hash=0;int sum=0,mx=0;')
edit('select83(index83,seed,src,ids,anchors);','std::vector<int> mass;select83(index83,seed,src,ids,anchors,mass);')
s=s[:s.index('  if(random)')]+s[s.index('  if(fixed){\n   std::set<size_t>'):]
s=s[:s.index('  pool.reserve')]+'''  pool.reserve(chosen*4);
  for(auto j:ids){
   int w=unit?1:mass[j];
   if(w<1)throw std::runtime_error("bad id");
   sum+=w;mx=std::max(mx,w);
   pool.insert(pool.end(),p+j*stride,p+j*stride+3);
   pool.push_back(w);
  }
  if(sum!=(unit?int(chosen):n))throw std::runtime_error("mass");
  p=pool.data();stride=4;
 }
 double fd=fixed?audit84(p,chosen,init):0;
'''+s[s.index(' v=Clk::now();'):]
edit('<<out[12]',"<<sum<<','<<mx<<','<<fd<<','<<a.hits<<','<<a.it<<','<<out[12]")
Path('adapter.cpp').write_text(s)
