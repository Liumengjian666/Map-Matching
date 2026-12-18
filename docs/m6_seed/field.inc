constexpr int radius=11,width=23;
using Scores=std::array<double,width*width>;
struct Field{
 Key lo,hi;int nx,ny;
 std::vector<float> a;
 size_t index(int x,int y,int z)const{return (size_t(z-lo[2])*ny+y-lo[1])*nx+x-lo[0];}
 void build(const float*p,int n,int stride){
  lo=hi=key(5*readp(p));
  for(int i=0;i<n;i++){
   auto k=key(5*readp(p+i*stride));
   for(int j=0;j<3;j++){lo[j]=std::min(lo[j],k[j]);hi[j]=std::max(hi[j],k[j]);}
  }
  for(int j=0;j<3;j++){lo[j]-=24;hi[j]+=24;}
  nx=hi[0]-lo[0]+1;ny=hi[1]-lo[1]+1;
  a.assign(size_t(nx)*ny*(hi[2]-lo[2]+1),0);
  for(int i=0;i<n;i++){
   V x=readp(p+i*stride);auto k=key(5*x);
   for(int u=k[0]-2;u<=k[0]+2;u++)for(int v=k[1]-2;v<=k[1]+2;v++)for(int w=k[2]-2;w<=k[2]+2;w++){
    double r2=(x-.2*V(u+.5,v+.5,w+.5)).squaredNorm();
    if(r2<=.09){auto& y=a[index(u,v,w)];y=std::max(y,float(exp(-50*r2)));}
   }
  }
 }
 const float* patch(const V& x)const{
  auto k=key(5*x);
  for(int j=0;j<3;j++)if(k[j]<lo[j]+radius||k[j]>hi[j]-radius)return nullptr;
  return &a[index(k[0]-radius,k[1]-radius,k[2])];
 }
 float at(const float* q,int i)const{return q[i/width*nx+i%width];}
} field;
bool strictPeak(const Scores& s,int i){
 if(i<width||i>=width*(width-1)||i%width==0||i%width==width-1)return false;
 for(int r=-1;r<=1;r++)for(int c=-1;c<=1;c++)
   if((r||c)&&s[i]<=s[i+r*width+c])return false;
 return true;
}
V shiftPeak(int i){return .2*V(i%width-radius,i/width-radius,0);}
