constexpr int radius=11,width=23;
using Scores=std::array<double,width*width>;
struct TileHash {
 size_t operator()(Key k) const {
  return unsigned(k[0])*73856093u^unsigned(k[1])*19349663u^unsigned(k[2])*83492791u;
 }
};
struct Field{
 static constexpr int side=16,nx=width;
 using Tile=std::array<float,side*side>;
 std::unordered_map<Key,Tile,TileHash> tiles;
 static int block(int i){return i/side-(i%side<0);}
 void build(const float*p,int n,int stride){
  for(int i=0;i<n;i++){
   V x=readp(p+i*stride);auto k=key(5*x);
   for(int u=k[0]-2;u<=k[0]+2;u++)for(int v=k[1]-2;v<=k[1]+2;v++)for(int w=k[2]-2;w<=k[2]+2;w++){
    double r2=(x-.2*V(u+.5,v+.5,w+.5)).squaredNorm();
    if(r2>.09)continue;
    int a=block(u),b=block(v);
    auto& y=tiles[{a,b,w}][(v-side*b)*side+(u-side*a)];
    y=std::max(y,float(exp(-50*r2)));
   }
  }
 }
 const float* patch(const V& x,float* buf)const{
  auto k=key(5*x);
  int x0=k[0]-radius,y0=k[1]-radius;
  bool any=false;
  for(int y=y0;y<y0+width;){
   int b=block(y),h=std::min((b+1)*side-y,y0+width-y);
   for(int u=x0;u<x0+width;){
    int a=block(u),n=std::min((a+1)*side-u,x0+width-u);
    auto tile=tiles.find({a,b,k[2]});
    if(tile!=tiles.end()){
     any=true;
     for(int r=0;r<h;r++)std::copy_n(tile->second.data()+(y+r-b*side)*side+u-a*side,n,buf+(y+r-y0)*width+u-x0);
    }
    u+=n;
   }
   y+=h;
  }
  return any?buf:nullptr;
 }
 float at(const float* q,int i)const{return q[i];}
} field;
