struct Axis { int kind=-1; double ratio=-1; V d=V::Zero(); };
Axis classify(const H &h,int hits){
 Axis a;
 if(!hits||!h.allFinite())return a;
 double scale=std::max(1.,h.norm()),eps=scale*1e-10;
 M st=h.topLeftCorner<3,3>(),rt=h.bottomLeftCorner<3,3>();
 SelfAdjointEigenSolver<M> rr(h.bottomRightCorner<3,3>());
 if(rr.info()!=Success||rr.eigenvalues()[0]<-eps)return a;
 for(int k=0;k<3;k++){
  V b=rt.transpose()*rr.eigenvectors().col(k);
  double l=rr.eigenvalues()[k];
  if(l>eps)st-=b*b.transpose()/l;
  else if(b.norm()>1e-8*scale)return a;
 }
 SelfAdjointEigenSolver<M> t((st+st.transpose())*.5);
 V l=t.eigenvalues();
 if(t.info()!=Success||l[0]<-eps||l[2]/hits<1e-4)return a;
 a.ratio=std::max(0.,l[0])/l[2];
 a.kind=(l.array()<=.10*l[2]).count();
 if(a.kind==1){
  if(l[1]<2*std::max(eps,l[0]))a.kind=-1;
  else a.d=t.eigenvectors().col(0);
 }
 return a;
}
Axis qualify(const Sum&s,int n){
 if(s.hits<250||5*s.hits<n)return {};
 Axis a=classify(s.h,s.hits);
 if(a.kind!=1)return a;
 if(s.en<100||s.hits-s.en<100)return {};
 Axis x=classify(s.even,s.en),y=classify(s.h-s.even,s.hits-s.en);
 if(x.kind!=1||y.kind!=1||std::min({fabs(x.d.dot(y.d)),fabs(x.d.dot(a.d)),fabs(y.d.dot(a.d))})<.9396926207859084)return {};
 return a;
}
bool prefer(const V&x,const V&d){
 if(!x.allFinite()||x.cwiseAbs().maxCoeff()>1e8)return false;
 double score[2][3];
 for(int j=0;j<3;j++){
  V y=x+(j==0?0:j==1?.5:-.5)*d;
  for(int f=1;f>=0;--f){
   Sum q;q.add(V::Zero(),y,f);
   if(!q.hits||(j==0&&f&&!q.fine))return false;
   score[f][j]=-q.cost;
  }
 }
 auto gap=[&](int f){return score[f][0]-std::max(score[f][1],score[f][2]);};
 return gap(1)>std::max(0.,gap(0));
}
