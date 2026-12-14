from pathlib import Path
s=Path('../m4_r8/mix.cpp').read_text()
def sub(old,new):
 global s
 assert s.count(old)==1,old
 s=s.replace(old,new)
sub('double Vbox;',r'''double Vbox;
std::string report;
bool audit=false,legacy=false;
std::ofstream ident,spectra;
void center9(Stat &v,const M &scatter,Key g,int id,bool active){
 const int n=v.v.n;
 SelfAdjointEigenSolver<M> eig(scatter/n);
 V raw=eig.eigenvalues();
 if(eig.info()!=Success||!raw.allFinite()||raw[2]<=0||raw[0]<-128*std::numeric_limits<double>::epsilon()*std::max(1.,raw[2])){
   std::cerr<<"BLOCKED "<<g[0]<<" "<<g[1]<<" "<<g[2]<<" "<<id<<" "<<n<<" "<<raw.transpose()<<std::endl;
   throw std::runtime_error("illegal spectrum");
 }
 V d=raw.cwiseMax(.01*raw[2]);
 M Q=eig.eigenvectors()*d.cwiseInverse().asDiagonal()*eig.eigenvectors().transpose();
 double alpha=n/std::sqrt(d.prod()*std::pow(2*M_PI,3));
 assert(Q.allFinite()&&std::isfinite(alpha)&&d[0]>0);
 if(active&&audit){
  int k[]={g[0],g[1],g[2],id,n};
  ident.write((char*)k,sizeof k);ident.write((char*)v.v.mu.data(),24);
  V old=(v.l.array()+1./n)*((n-1.)/n);
  old=old.cwiseMax(.01*old[2]);
  double rec[]={double(id),double(n),raw[0],raw[1],raw[2],old[0],old[1],old[2],d[0],d[1],d[2],v.v.Q.norm(),Q.norm(),(Q-v.v.Q).norm(),v.v.alpha,alpha};
  spectra.write((char*)rec,sizeof rec);
 }
 if(!legacy){v.v.Q=Q;v.v.alpha=alpha;}
}''')
sub('double start=omp_get_wtime();\n std::vector', '''report=path;audit=getenv("R9_AUDIT");legacy=getenv("R9_LEGACY");
 if(audit){ident.open(report+"/ids",std::ios::binary);spectra.open(report+"/spectra",std::ios::binary);}
 double start=omp_get_wtime();
 std::vector''')
sub('Key g=order[i].first;', 'int first=i;Key g=order[i].first;')
sub('Cell& r=cell(g);', '''M parent=M::Zero(),sub[8];for(auto &v:sub)v.setZero();
  for(int j=first;j<i;j++){
    V x=readp(p+stride*order[j].second),e=x-u.v.mu;parent.noalias()+=e*e.transpose();
    Key h=key(2*x);int id=0;for(int l=0;l<3;l++)id=2*id+h[l]-2*g[l];
    if(b[id].n>=6&&child[id].v.n==b[id].n){e=x-child[id].v.mu;sub[id].noalias()+=e*e.transpose();}
  }
  center9(u,parent,g,-1,!(split&&eligible));
  for(int j=0;j<8;j++)if(b[j].n>=6)center9(child[j],sub[j],g,j,split&&eligible);
  Cell& r=cell(g);''')
sub('std::ofstream f(std::string(path)+"/stats");','if(audit){ident.close();spectra.close();}\n std::ofstream f(std::string(path)+"/stats");')
sub('Receipt align8(',r'''void diagnose9(const float*p,int n,int stride,const T&t,const Sum &s){
 std::ofstream o(report+"/linear",std::ios::app);
 double coarse=0,fine=0,out=0,maximum=0;
 for(int i=0;i<n;i++){
  V x=t.topLeftCorner<3,3>()*readp(p+stride*i)+t.topRightCorner<3,1>();auto g=key(x);
  double a=0,b=0,m=0;
  for(int k=0;k<7;k++){
   auto v=g;if(k)v[(k-1)/2]+=k%2?1:-1;
   const auto&c=cell(v);
   for(int j=0;j<c.num;j++){
    const auto&l=leaves[c.begin+j];V e=x-l.mu;
    double y=l.alpha*exp(-.5*std::max(0.,e.dot(l.Q*e)));
    (l.h==1?a:b)+=y;m=std::max(m,y);
   }
  }
  double den=.55+a+b;coarse+=a/den;fine+=b/den;out+=.55/den;maximum+=m/den;
 }
 assert(fabs(fine-s.fmass)<1e-7&&fabs(coarse+fine+out-n)<1e-6);
 o<<std::setprecision(17)<<coarse/n<<" "<<fine/n<<" "<<out/n<<" "<<maximum/n<<" "<<s.g.norm()<<" "<<s.h.trace();
 for(int i=0;i<6;i++)o<<" "<<s.g[i];
 for(int i=0;i<36;i++)o<<" "<<s.h.data()[i];
 o<<std::endl;
}
Receipt align8(''')
sub('a.ms=1000*(omp_get_wtime()-start);return a;', '''a.ms=1000*(omp_get_wtime()-start);
 if(audit){
  T seed=Map<const Matrix4f>(guess).cast<double>();
  diagnose9(p,n,stride,seed,eval8(p,n,stride,seed));
 }
 return a;''')
sub('for(int j=0;j<35&&s.hits>=250;j++){','static int call=0;bool diagnosticOnly=legacy&&audit&&(++call>1||getenv("R9_SEED_ONLY"));\n for(int j=0;!diagnosticOnly&&j<35&&s.hits>=250;j++){')
Path('../../run/build/mix9.cpp').write_text(s)
