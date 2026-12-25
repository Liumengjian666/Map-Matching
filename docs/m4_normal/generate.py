from pathlib import Path
s=(Path.home()/'m4_open_ws/run/build/kernel.cpp').read_text()
def once(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
once('struct Sum{','''static std::vector<V> projected;
static bool flatten=false;
static int firstChild;
struct Sum{
 int changed=0;''')
once('V e=x-l.mu,y=l.Q*e;','''V e=x-l.mu;
      double actual=e.squaredNorm();
      bool use=flatten&&l.h<1;
      if(use)e=x-projected[c.begin+j-firstChild];
      V y=l.Q*e;''')
once('double dist=e.squaredNorm(),a=', 'double dist=actual,a=')
once('den+=a;if(l.h<1)fm+=a;', '''if(use&&a>0&&projected[c.begin+j-firstChild]!=l.mu)++changed;
      den+=a;if(l.h<1)fm+=a;''')
once('s.cost+=a.cost;', 's.changed+=a.changed;s.cost+=a.cost;')
once('auto coarse=std::move(table);','flatten=getenv("PROJECT96");auto coarse=std::move(table);')
once('nodes.resize(table.size());','''nodes.resize(table.size());
 firstChild=int(base.size());
 int np=0,nl=0;double worst=0;
 std::ofstream shifts(std::string(path)+"/offset.csv");
 shifts<<"x,y,z,n,offset\\n"<<std::setprecision(16);''')
once('for(int j=0;j<u.fine.num;j++)base.push_back(leaves[u.fine.begin+j]);','''V bary=V::Zero();
   if(u.plane)np++;
   for(int j=0;j<u.fine.num;j++){
    const auto &l=leaves[u.fine.begin+j];
    base.push_back(l);
    V center=l.mu;
    if(u.plane){
     auto &a=*u.plane;
     double h=a.n.dot(l.mu-a.mu);
     center-=h*a.n;
     assert(fabs(a.n.dot(center-a.mu))<1e-9 && (l.mu-center).cross(a.n).norm()<1e-9);
     shifts<<u.coarse.key[0]<<','<<u.coarse.key[1]<<','<<u.coarse.key[2]<<','<<l.n<<','<<h<<'\\n';
     nl++;
    }
    projected.push_back(center);bary+=center*l.n;
   }
   worst=std::max(worst,(bary/npts-base[u.coarse.begin].mu).norm());
   assert(worst<1e-9);''')
once('trace.open(std::string(path)+"/selection.csv");','''assert(np>0&&nl>0&&projected.size()+firstChild==leaves.size());
 std::ofstream cert(std::string(path)+"/cert");
 cert<<std::setprecision(16)<<np<<" "<<nl<<" "<<worst<<" "<<projected.capacity()*sizeof(V);
 if(flatten&&getenv("REPLAY85")){
  table.swap(mixed);
  int num=0;double mx=0;
  for(int i=firstChild;i<int(leaves.size())&&num<48;i++){
   const auto &l=leaves[i];if(l.mu==projected[i-firstChild])continue;
   V x=l.mu+V(.013,.017,.021),p(2,-3,1);
   if((x.array()-x.array().round()).abs().minCoeff()<1e-4)continue;
   T seed=T::Identity();seed.topRightCorner<3,1>()=x-p;
   auto f=[&](T a){Sum z;z.add(a.topLeftCorner<3,3>()*p,a.topRightCorner<3,1>());return z;};
   Sum z=f(seed);if(!z.changed)continue;
   flatten=false;Sum raw=f(seed);flatten=true;
   assert(raw.hits==z.hits&&raw.fine==z.fine&&raw.tests==z.tests);
   for(int j=0;j<6;j++){
    W d=W::Zero();d[j]=1e-6;
    double fd=(f(move8(seed,d)).cost-f(move8(seed,-d)).cost)/2e-6;
    double err=fabs(fd-z.g[j])/(1+fabs(z.g[j]));
    assert(err<=1e-5);mx=std::max(mx,err);
   }
   num++;
  }
  assert(num);cert<<" "<<num<<" "<<mx;table.swap(mixed);
 }
 cert<<std::endl;
 trace.open(std::string(path)+"/selection.csv");''')
once('selection_ms\\n','selection_ms,changed_pairs\\n')
once("<<1000*(omp_get_wtime()-start)<<'\\n';","<<1000*(omp_get_wtime()-start);")
once('Receipt solve(', 'static int finalChanged;\nReceipt solve(')
once('a.hits=s.hits;', 'finalChanged=s.changed;a.hits=s.hits;')
once('if(ok)table.swap(mixed);\n return result;',"""if(ok)table.swap(mixed);
 trace<<','<<finalChanged<<'\\n';
 return result;""")
Path('../../run/build/kernel.cpp').write_text(s)
