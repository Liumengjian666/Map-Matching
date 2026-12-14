from pathlib import Path
s=Path('link.cpp').read_text()
s=s.replace('H even=','H observed=H::Zero();H even=').replace('bool half=false','bool half=false,bool measure=false').replace('M q=M::Zero();','M neg=M::Zero(),q=M::Zero();').replace('q+=a*l.Q;', 'if(measure)neg.noalias()+=a*y*y.transpose();q+=a*l.Q;')
s=s.replace('   if(half){','''   if(measure){
    M info=q-neg/den+b*b.transpose();
    Matrix<double,3,6> J;J<<M::Identity(),j;
    H v=J.transpose()*info*J;
    observed+=v;
    if(half)even+=v;
   }else if(half){''').replace('groups&&i%2==0);','groups&&i%2==0,groups);').replace('s.en+=a.en;', 's.observed+=a.observed;s.en+=a.en;')
s=s.replace('if(linkOn)ax=qualify(s,n);','''if(linkOn){
  Sum test=s;test.h=s.observed;
  SelfAdjointEigenSolver<H> es(test.h,EigenvaluesOnly);
  if(es.info()==Success&&es.eigenvalues()[0]>=-1e-10*std::max(1.,test.h.norm()))ax=qualify(test,n);
 }''')
s=s.replace('assert(key(V(-.2','''assert(classify(-toy,500).kind==-1);
 double w=exp(-.5)/(.55+2*exp(-.5));
 assert(fabs(2*w-(w+ w)+(w-w)*(w-w))<1e-14);
 assert(key(V(-.2''')
s=s.replace('  Sum s=f(t);','''  Sum measured;measured.add(p,x-p,fine,true,true);
  for(int l=0;l<3;l++){
   W dv=W::Unit(l)*1e-6;
   V num=(f(move8(t,dv)).g.head<3>()-f(move8(t,-dv)).g.head<3>())/2e-6;
   V col=measured.observed.col(l).head<3>();
   worst=std::max(worst,(num-col).norm()/(1+col.norm()));
  }
  Sum s=f(t);''')
Path('correction/observed.cpp').write_text(s)
for name in ['suite.sh','build.sh','evaluate_link.py']:
 t=Path(name).read_text().replace('../../run','../../run2').replace("parents[1]/'run'","parents[1]/'run2'").replace('python3 generate.py','python3 correction/make.py').replace(' link.cpp',' correction/observed.cpp').replace('Path(__file__).resolve().parent','Path(__file__).resolve().parent.parent')
 if name=='evaluate_link.py':
  t=t.replace("rows=[];cost", "run=Path(__file__).resolve().parents[3]/'run2'\nrows=[];cost")
  t=t.replace("df.to_csv(","import os;os.chdir('correction')\ndf.to_csv(")
 Path('correction/'+name).write_text(t)
