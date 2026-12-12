#include "mix.cpp"
int main(){
 table.resize(128);
 for(int i=-2;i<=2;i++){
  auto &c=cell({i,0,0});c.key={i,0,0};c.begin=leaves.size();c.num=i==0?2:1;
  for(int j=0;j<c.num;j++){
   Leaf v;v.mu=V(i+(j+.5)/c.num,.4,.6);v.h=1./c.num;v.n=20;
   v.Q=M::Identity()*20;v.alpha=4.;leaves.push_back(v);
  }
 }
 float p[]={-.1f,.4f,.6f, .1f,.4f,.6f, .99f,.4f,.6f, 1.001f,.3f,.2f, 30,0,0};
 for(double u:{0.,.06,-1.,60.}){
  T t=T::Identity();t(0,3)=u;
  Sum s=eval8(p,5,3,t);double ref=0;int hits=0;
  for(int j=0;j<5;j++){
   V x=readp(p+3*j)+V(u,0,0);
   double z=.55;bool ok=false;
   for(auto &l:leaves)if(fabs(floor(l.mu.x())-floor(x.x()))<=1){
    V e=x-l.mu;z+=l.alpha*exp(-10*e.squaredNorm());ok|=e.norm()<=sqrt(3.)*l.h;
   }
   ref-=log(z);hits+=ok;
  }
  assert(fabs(ref-s.cost)<1e-10&&hits==s.hits);
  std::cout<<u<<" shift "<<hits<<" hits objective "<<s.cost<<" abs_error "<<fabs(ref-s.cost)<<"\n";
 }
 V e(.1,-.2,.5);M R=AngleAxisd(.4,V::UnitZ()).toRotationMatrix();
 M Q=V(2,3,4).asDiagonal();double k=1000;
 V v=k*R*e;M A=R*Q*R.transpose()/(k*k);
 assert(fabs(v.dot(A*v)-e.dot(Q*e))<1e-12);
 assert(fabs(k*k*k*sqrt(A.determinant())-sqrt(Q.determinant()))<1e-12);
 std::cout<<"coordinate and unit conversion OK (fixed association)\n";
}
