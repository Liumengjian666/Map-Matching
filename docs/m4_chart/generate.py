from pathlib import Path
s=(Path.home()/'m4_open_ws/run/build/kernel.cpp').read_text()
def edit(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
edit('struct Sum{',Path('surface.hpp').read_text()+'''
struct Sum{
 int footprint=0;''')
edit('   M q=M::Zero();V b=V::Zero();','   bool surface=false;M q=M::Zero();V b=V::Zero();')
edit('      V e=x-l.mu,y=l.Q*e;', '''      auto *patch=active97[c.begin];
      if(patch){
       for(const auto&h:patch->charts){
        V z=h.rot*x+h.tr;
        int u=int(std::floor(z.x()*20+.5)),v0=int(std::floor(z.y()*20+.5));
        if(unsigned(u)>=unsigned(h.cols)||unsigned(v0)>=unsigned(h.rows))continue;
        const auto &px=h.box[u*h.rows+v0];if(px.alpha==0)continue;
        double err=z.z()-(plane97?0:px.h);
        double a=px.alpha*std::exp(-.5*h.inv*err*err);
        den+=a;fm+=a;
        q.noalias()+=(a*h.inv)*h.n*h.n.transpose();b+=(a*h.inv*err)*h.n;
        double dist=(x-px.pos).squaredNorm();
        if(dist<=.09){surface=true;if(dist<best){best=dist;fineBest=true;}}
       }
       continue;
      }
      V e=x-l.mu,y=l.Q*e;''')
edit('hits+=best<1e100;', 'footprint+=surface;hits+=best<1e100;')
edit('s.cost+=a.cost;', 's.footprint+=a.footprint;s.cost+=a.cost;')
edit('Receipt solve(','''static Sum terminal;
Receipt solve(''')
edit('a.hits=s.hits;', 'terminal=s;a.hits=s.hits;')
s=s[:s.index('static std::vector<Cell> mixed;')]+'''void build8(const float*p,int n,int stride,bool split,const char*path){
 enabled=getenv("GATE89");
 buildBase(p,n,stride,false,path);load97(path);
 nodes.resize(table.size());
 for(size_t i=0;i<table.size();i++){
  auto &u=nodes[i];u.coarse=table[i];if(!u.coarse.num)continue;
  auto it=parents.find(u.coarse.key);if(it!=parents.end())u.plane=&it->second;
 }
 trace.open(std::string(path)+"/selection.csv");
 trace<<"seen,group0,group1,qualified,ratio,dx,dy,dz,selection_ms,replaced,footprint,fine,mass,start,end,fd,checks"<<std::endl<<std::setprecision(16);
}
'''+s[s.index('Receipt align8('):]
s=s[:s.index(' if(ok)table.swap(mixed);')]+''' std::vector<int> selected;
 if(ok&&!getenv("OFF97"))for(int id:seen){
  auto &u=nodes[id];auto v=groups97.find(u.coarse.begin);
  if(v==groups97.end())continue;
  double a=d.dot(u.plane->n);
  if(d.dot(v->second.response*d)>a*a){
    active97[u.coarse.begin]=&v->second;selected.push_back(u.coarse.begin);
  }
 }
 double ms=1000*(omp_get_wtime()-start);
 double worst=0;int num=0;
 if(getenv("REPLAY85"))for(int id:selected){
  if(num>=24)break;
  const auto&h=active97[id]->charts.front();
  for(auto&px:h.box)if(px.alpha>0){
   V x=px.pos,p0(2,-3,1);if((x.array()-x.array().round()).abs().minCoeff()<1e-4)continue;
   bool safe=true;auto g=key(x);
   for(int m=0;m<7;m++){
    auto v=g;if(m)v[(m-1)/2]+=m%2?1:-1;
    auto &c=cell(v);if(!c.num||!active97[c.begin])continue;
    for(auto&l:active97[c.begin]->charts){
     V z=(l.rot*x+l.tr)*20;
     for(int q=0;q<2;q++)if(fabs(fabs(z[q]-round(z[q]))-.5)<1e-3)safe=false;
    }
   }
   if(!safe)continue;
   T seed=T::Identity();seed.topRightCorner<3,1>()=x-p0;
   auto fun=[&](T u){Sum s;s.add(u.topLeftCorner<3,3>()*p0,u.topRightCorner<3,1>());return s;};
   Sum s=fun(seed);if(!s.footprint||s.fmass<=0)continue;
   for(int j=0;j<6;j++){
    W delta=W::Unit(j)*1e-6;
    double fd=(fun(move8(seed,delta)).cost-fun(move8(seed,-delta)).cost)/2e-6;
    double err=fabs(fd-s.g[j])/(1+fabs(s.g[j]));assert(err<=1e-5);worst=std::max(worst,err);
   }
   num++;break;
  }
 }
 auto result=solve(p,n,stride,guess,out);
 trace<<seen.size()<<','<<count[0]<<','<<count[1]<<','<<ok<<','<<ratio<<','<<d.x()<<','<<d.y()<<','<<d.z()<<','<<ms<<','<<selected.size()<<','<<terminal.footprint<<','<<terminal.fine<<','<<terminal.fmass<<','<<result.start<<','<<result.end<<','<<worst<<','<<num<<std::endl;
 for(int id:selected)active97[id]=nullptr;
 return result;
}
'''
Path('../../run/build/kernel.cpp').write_text(s)
