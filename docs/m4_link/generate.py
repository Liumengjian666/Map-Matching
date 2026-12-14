from pathlib import Path
s=Path('../m4_r8/mix.cpp').read_text()
def sub(x,y):
 global s
 assert s.count(x)==1,x
 s=s.replace(x,y)
sub('int begin=0,num=0;', 'int begin=0,num=0,alt=-1;')
sub('double Vbox;', '''double Vbox;
std::vector<Leaf> parents;
std::vector<unsigned char> selected;
std::ofstream diag;
bool linkOn=false;
''')
sub('double start=omp_get_wtime();\n std::vector','''diag.open(std::string(path)+"/link.csv");
 diag<<"weak,ratio,dx,dy,dz,chosen,active_ms\\n";
 linkOn=getenv("LINK_ON")!=nullptr;
 double start=omp_get_wtime();
 std::vector''')
sub('nfine+=a.n;', 'r.alt=parents.size();parents.push_back(u.v);nfine+=a.n;')
sub('assert(covered==count', 'for(auto&v:parents)v.alpha*=.45*Vbox/covered;\n assert(covered==count')
sub('leaves.capacity()*sizeof(Leaf)','(parents.capacity()+leaves.capacity())*sizeof(Leaf)')
sub('void add(V r,V t){','''H even=H::Zero();int en=0;
 void add(V r,V t,bool detail=true,bool half=false){''')
sub('for(int j=0;j<c.num;j++){\n      const auto &l=leaves[c.begin+j];','''bool coarse=!detail&&c.alt>=0;
     for(int j=0;j<(coarse?1:c.num);j++){
      const auto &l=coarse?parents[c.alt]:leaves[c.begin+j];''')
sub('hits+=best<1e100;', 'if(half)en+=best<1e100;hits+=best<1e100;')
sub('M qj=q*j;', '''M qj=q*j;
   if(half){
    even.topLeftCorner<3,3>()+=q;even.topRightCorner<3,3>()+=qj;
    even.bottomRightCorner<3,3>().noalias()+=j.transpose()*qj;
   }''')
sub('int stride,const T&t){','int stride,const T&t,bool groups=false){')
sub('sums[k].add(rot*readp(p+stride*i),tr);','sums[k].add(rot*readp(p+stride*i),tr,selected[i],groups&&i%2==0);')
sub('s.cost+=a.cost;', 's.en+=a.en;s.even+=a.even;s.cost+=a.cost;')
sub('s.h.bottomLeftCorner','s.even.bottomLeftCorner<3,3>()=s.even.topRightCorner<3,3>().transpose();\n s.h.bottomLeftCorner')
sub('Receipt align8(',Path('direction.inc').read_text()+'\nReceipt align8(')
sub('Sum s=eval8(p,n,stride,t);','''selected.assign(n,0);
 Sum s=eval8(p,n,stride,t,linkOn);
 Axis ax; int count=0;
 if(linkOn)ax=qualify(s,n);
 if(ax.kind==1){
  #pragma omp parallel for num_threads(8) schedule(static) reduction(+:count)
  for(int i=0;i<n;i++){
   V x=t.topLeftCorner<3,3>()*readp(p+stride*i)+t.topRightCorner<3,1>();
   selected[i]=prefer(x,ax.d);count+=selected[i];
  }
  if(count)s=eval8(p,n,stride,t);
 }
 double gate=(omp_get_wtime()-start)*1000;
 diag<<ax.kind<<','<<ax.ratio<<','<<ax.d.x()<<','<<ax.d.y()<<','<<ax.d.z()<<','<<count<<','<<gate<<'\\n';''')
sub('assert(key(V(-.2','''H toy=H::Identity();toy(0,0)=.01;
 Sum sample;sample.h=toy;sample.even=.5*toy;sample.hits=500;sample.en=250;
 assert(qualify(sample,500).kind==1);
 sample.h(1,1)=.01;assert(qualify(sample,500).kind==2);
 sample.hits=0;assert(qualify(sample,500).kind==-1);
 assert(key(V(-.2''')
sub('for(int k=0;k<12;k++){','for(bool fine:{false,true})for(int k=0;k<12;k++){')
sub('u.topRightCorner<3,1>());return s;', 'u.topRightCorner<3,1>(),fine);return s;')
sub('for(auto&l:leaves){','''for(auto&c:table)for(int z=0;z<(fine||c.alt<0?c.num:1);z++){
    const auto&l=(!fine&&c.alt>=0)?parents[c.alt]:leaves[c.begin+z];''')
Path('link.cpp').write_text(s)
