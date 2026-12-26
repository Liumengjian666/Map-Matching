from pathlib import Path
s=Path('../m4_chart/kernel.cpp').read_text()
def splice(a,b,x):
 global s
 i=s.index(a);s=s[:i]+x+s[s.index(b,i):]
splice('struct Pixel97','struct Sum{',Path('surface.hpp').read_text())
splice('        if(unsigned(u)', '       }\n       continue;', '''
        if(unsigned(u)<unsigned(h.cols)&&unsigned(v0)<unsigned(h.rows)){
          const auto &px=h.box[u*h.rows+v0];
          if(px.alpha>0){
           double dist=(x-px.pos).squaredNorm();
           if(dist<=.09){surface=true;if(dist<best){best=dist;fineBest=true;}}
          }
        }
        for(int i=std::max(0,u-ru);i<=std::min(h.cols-1,u+ru);i++)
        for(int j=std::max(0,v0-rv);j<=std::min(h.rows-1,v0+rv);j++){
          const auto& px=h.box[i*h.rows+j];if(!px.alpha)continue;
          double du=z.x()-px.x,dv=z.y()-px.y;
          double U=bu*bu-du*du,W=bv*bv-dv*dv;if(U<=0||W<=0)continue;
          double err=z.z()-(plane97?0:px.h);
          double l=U*W/(bu*bu*bv*bv);
          double a=px.alpha*std::exp(-.5*h.inv*err*err)*l*l;
          den+=a;fm+=a;
          V grad(4*du/U,4*dv/W,h.inv*err);
          V curv(4*(bu*bu+du*du)/(U*U),4*(bv*bv+dv*dv)/(W*W),h.inv);
          b.noalias()+=h.rot.transpose()*(a*grad);
          q.noalias()+=h.rot.transpose()*(a*curv).asDiagonal()*h.rot;
        }
''')
s=s.replace('   if(trial.hits<250', '''   if(getenv("REPLAY85")&&s.fmass>0&&trial.fmass>0){
    int crosses=0;
    for(int i=0;i<n;i++){
     V src=readp(p+stride*i),x=t.topLeftCorner<3,3>()*src+t.topRightCorner<3,1>(),y=u.topLeftCorner<3,3>()*src+u.topRightCorner<3,1>();
     auto& c=cell(key(x)); if(!c.num||key(x)!=key(y)||!active97[c.begin])continue;
     for(auto& h:active97[c.begin]->charts){
      V a=h.rot*x+h.tr,b=h.rot*y+h.tr;
      int r=lround(a.x()*20),w=lround(a.y()*20);
      if(unsigned(r)>=unsigned(h.cols)||unsigned(w)>=unsigned(h.rows)||(r==lround(b.x()*20)&&w==lround(b.y()*20)))continue;
      auto& v=h.box[r*h.rows+w];
      if(v.alpha>0&&(x-v.pos).norm()<=.30&&std::max(fabs(a.x()-v.x),fabs(b.x()-v.x))<bu&&std::max(fabs(a.y()-v.y),fabs(b.y()-v.y))<bv)crosses++;
     }
    }
    std::cerr<<"cross98 "<<crosses<<" "<<s.cost<<" "<<trial.cost<<std::endl;
   }
   if(trial.hits<250''')
Path('../../run/build/kernel.cpp').write_text(s)
