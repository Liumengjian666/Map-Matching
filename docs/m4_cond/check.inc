
void test90(){
 V d=V(2,-3,1).normalized();
 M R=AngleAxisd(.74,V(1,2,3).normalized()).toRotationMatrix();
 double worst=0;int tested=0;
 table.swap(mixed);weak90=d;
 for(size_t k=0;k<table.size()&&tested<12;k++){
  auto c=table[k];if(c.num<2)continue;
  Leaf p=leaves[parent90[k].begin],*f=&leaves[c.begin];
  V x=f[0].mu+V(.001,.002,.003);
  Term90 a,b,z;
  if(!cond90(p,f,c.num,x,d,a))continue;
  assert(cond90(p,f,c.num,x,-d,b));
  assert(fabs(a.a-b.a)<1e-8*std::max(1.,a.a)&&(a.b-b.b).norm()<1e-8);
  auto rot=[&](Leaf l){l.mu=R*(l.mu-x);l.Q=R*l.Q*R.transpose();return l;};
  Leaf fr[8];for(int i=0;i<c.num;i++)fr[i]=rot(f[i]);
  assert(cond90(rot(p),fr,c.num,V::Zero(),R*d,z));
  assert(fabs(a.a-z.a)<1e-8*std::max(1.,a.a)&&(R*a.b-z.b).norm()<1e-8);
  assert((R*a.q*R.transpose()-z.q).norm()<1e-8*a.q.norm());
  assert(SelfAdjointEigenSolver<M>(a.q).eigenvalues().minCoeff()>0);
  Leaf dup[2]={p,p};for(auto& l:dup){l.alpha*=.5;l.h=1;}
  Term90 same;V xx=p.mu+V(.002,.001,.003);
  if(cond90(p,dup,2,xx,d,same)){
   assert(fabs(log(same.a)-Marginal90(p,xx,d).logj)<1e-8);
   assert((same.b-p.Q*(xx-p.mu)).norm()<1e-8);
  }
  Term90 far;assert(!cond90(p,f,c.num,x+5*d.unitOrthogonal(),d,far));
  V r(2,-3,1);T t=T::Identity();t.topRightCorner<3,1>()=x-r;
  auto eval=[&](const T& u){
   V rr=u.topLeftCorner<3,3>()*r,tr=u.topRightCorner<3,1>();
   assert(key(rr+tr)==key(x));Sum z;z.add(rr,tr);return z;
  };
  Sum s=eval(t);assert(s.fmass>0);
  for(int i=0;i<6;i++){
   W h=W::Unit(i)*1e-6;
   double val=(eval(move8(t,h)).cost-eval(move8(t,-h)).cost)/2e-6;
   worst=std::max(worst,std::abs(val-s.g[i])/std::max(1.,fabs(val)));
  }
  if(!tested){
   double sum=0;
   for(int j=-8000;j<=8000;j++){
    Term90 v;assert(cond90(p,f,c.num,x+(.001*j)*d,d,v));sum+=.001*v.a;
   }
   double ratio=sum/std::exp(Marginal90(p,x,d).logm);
   std::cout<<std::setprecision(16)<<"integral "<<ratio<<std::endl;
   assert(std::abs(ratio-1)<1e-8);
  }
  tested++;
 }
 table.swap(mixed);weak90.setZero();
 std::cout<<"conditional_fd "<<tested<<" "<<worst<<std::endl;
 assert(tested==12&&worst<=1e-5);
}
