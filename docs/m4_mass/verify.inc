// Only for replayed states. Exclude boundary crossings from the derivative test.
double audit84(const float*p,int n,const float*guess){
 T t=Map<const Matrix4f>(guess).cast<double>();
 auto R=t.topLeftCorner<3,3>();auto tr=t.topRightCorner<3,1>();
 std::vector<float> pool;
 double cost=0; H h=H::Zero(); W g=W::Zero();int hits=0;
 for(int i=0;i<n;i++){
  auto q=p+4*i;V r=R*readp(q),x=r+tr;
  if((x.array()-x.array().round()).abs().minCoeff()<1e-5*(1+r.norm()))continue;
  pool.insert(pool.end(),q,q+4);
  Sum a;a.add(r,tr);
  cost+=q[3]*a.cost;g+=q[3]*a.g;h+=q[3]*a.h;hits+=a.hits;
 }
 h.bottomLeftCorner<3,3>()=h.topRightCorner<3,3>().transpose();
 auto f=[&](T u){return eval8(pool.data(),pool.size()/4,4,u);};
 auto a=f(t);
 if(hits<250||hits!=a.hits||fabs(a.cost-cost)>1e-9*(1+fabs(cost))||
    (g-a.g).norm()>1e-9*(1+g.norm())||(h-a.h).norm()>1e-9*(1+h.norm()))
  throw std::runtime_error("weighted sums");
 W fd;
 for(int k=0;k<6;k++){
  W d=W::Zero();d[k]=1e-6;
  fd[k]=(f(move8(t,d)).cost-f(move8(t,-d)).cost)/2e-6;
 }
 double e=(fd-g).norm()/std::max(1.,g.norm());
 if(!(e<=1e-5))throw std::runtime_error("derivative");
 return e;
}
