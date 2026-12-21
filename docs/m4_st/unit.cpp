#include <bievr_lio/utils.h>
#include "project.hpp"
#include <iostream>
using namespace wp;
int main(){
 auto R=Eigen::AngleAxisd(.72,V3(1,2,3).normalized()).toRotationMatrix();
 auto d=D(R),di=D(R,true);
 double err=(d*di-Matrix66::Identity()).norm();
 for(int dim=0;dim<=2;dim++){
  E3 A=V3(1,2,4).asDiagonal(),B=R*.6,C=B.transpose()*A.inverse()*B;
  C.diagonal()+=V3(dim?0.01:1,dim==2?.025:1,1);
  Matrix66 h;h<<A,B,B.transpose(),C;
  IterationTrace t;t.pose.linear()=R;t.H=di.transpose()*h*di;t.group_a=t.H*.5;t.count=500;t.a_count=250;
  auto q=m2native::qualify(t,1000);
  auto P=projector(t,q);
  auto test=[&](double e){err=std::max(err,e);};
  test(fabs(P.trace()-(dim==1)));test((P*P-P).norm());test((P-P.transpose()).norm());
  test((h*P).topRows<3>().norm());
  t.count=249;test(projector(t,m2native::qualify(t,1000)).norm());
  for(auto x:{R,E3::Identity().eval()}){
   auto L=local(P,x);
   V3 p(.7,-2,3);Eigen::Matrix<double,3,6> j;j<<-x*skew(p),x;
   Row6 base=j.row(2),inc=.3*j.row(0)-.15*j.row(1),jac=base+inc*L;
   test((jac*D(x)-(base*D(x)+inc*D(x)*P)).norm());
   test((inc*local(Matrix66::Identity(),x)-inc).norm());test((inc*local(Matrix66::Zero(),x)).norm());
   auto step=[&](Vector6 z)->V3{
    V3 w=z.head<3>();if(w.norm()==0)return x*(p+z.tail<3>());
    return x*(Eigen::AngleAxisd(w.norm(),w.normalized())*p+z.tail<3>());
   };
   for(int a=0;a<6;a++){
    Vector6 v=1e-6*Vector6::Unit(a);
    V3 diff=(step(v)-step(-v))/2e-6,proj=(step(L*v)-step(-L*v))/2e-6;
    test(fabs(diff.z()+V3(.3,-.15,0).dot(proj)-jac[a]));
    test(fabs(V3(.3,-.15,1).dot(diff)-(base+inc)[a]));
   }
  }
 }
 std::cout<<"max_abs "<<err<<std::endl;
 return !std::isfinite(err)||err>1e-6;
}
