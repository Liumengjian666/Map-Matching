static V weak90=V::Zero();
static std::vector<Cell> parent90;
struct Marginal90 {
 M P; V grad;
 double logm,logj,dist,perp;
 Marginal90(const Leaf& l,const V& x,const V& d){
  V u=l.Q*d,e=x-l.mu;
  double z=d.dot(u);assert(z>0);
  P=l.Q-u*u.transpose()/z;
  grad=P*e;
  logm=std::log(l.alpha)+.5*std::log(2*M_PI/z)-.5*e.dot(grad);
  logj=std::log(l.alpha)-.5*e.dot(l.Q*e);
  dist=e.squaredNorm();perp=(e-e.dot(d)*d).squaredNorm();
 }
};
double norm90(double* l,int n){
 double m=*std::max_element(l,l+n),sum=0;
 for(int i=0;i<n;i++){l[i]=std::exp(l[i]-m);sum+=l[i];}
 for(int i=0;i<n;i++)l[i]/=sum;
 return m+std::log(sum);
}
struct Term90{V b;M q;double a,best=1e100;};
bool cond90(const Leaf& p,const Leaf* f,int n,const V& x,const V& d,Term90& o){
 assert(n>=2&&n<=8);
 Marginal90 c(p,x,d);
 double lj[8],lm[8];V gy[8];bool near=false;
 for(int i=0;i<n;i++){
  Marginal90 a(f[i],x,d);
  gy[i]=a.grad;lj[i]=a.logj;lm[i]=a.logm;
  double bound=3*f[i].h*f[i].h;
  near|=a.perp<=bound;
  if(a.dist<=bound)o.best=std::min(o.best,a.dist);
 }
 if(!near)return false;
 double my=norm90(lm,n);
 if(my<c.logm)return false;
 o.a=std::exp(norm90(lj,n)+(c.logm-my));
 V mean=V::Zero();o.q=c.P;o.b=c.grad;
 for(int i=0;i<n;i++){
  mean+=lm[i]*gy[i];
  o.b+=lj[i]*(f[i].Q*(x-f[i].mu));
  o.q+=lj[i]*f[i].Q;
 }
 o.b-=mean;
 for(int i=0;i<n;i++){
  V v=gy[i]-mean;o.q.noalias()+=lm[i]*v*v.transpose();
 }
 return true;
}
