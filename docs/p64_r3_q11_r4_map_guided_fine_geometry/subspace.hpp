// Included by the isolated Q10-B causal runner after its scorer definitions.
struct R2Slot {
  double u, reward;
  int support, mode;
  Pose t;
};

Pose r2_pose(const Pose& anchor, const q1::Vec6& xi) {
  Eigen::Vector3d w=xi.tail<3>()/5.;
  double a=w.norm();
  Eigen::Matrix3d K;
  K<<0,-w.z(),w.y(),w.z(),0,-w.x(),-w.y(),w.x(),0;
  Eigen::Matrix3d J=Eigen::Matrix3d::Identity()+.5*K+K*K/6.;
  if(a>1e-4)J=Eigen::Matrix3d::Identity()+(1-std::cos(a))/(a*a)*K+(a-std::sin(a))/(a*a*a)*K*K;
  Pose d=Pose::Identity();
  if(a>1e-12)d.topLeftCorner<3,3>()=Eigen::AngleAxisd(a,w/a).toRotationMatrix().cast<float>();
  d.block<3,1>(0,3)=(J*xi.head<3>()).cast<float>();
  return anchor*d;
}

std::vector<R2Slot> r2_search(InstrumentedScorer& ndt, const Cloud& cloud, const Pose& pred,
                              const Diagnostic& h, double deadline, int& calls, double radius=.50, int bank=0) {
  using Strong=Eigen::Matrix<double,5,1>;
  using ClockLocal=std::chrono::steady_clock;
  const auto start=ClockLocal::now();
  const auto within=[&](){return std::chrono::duration<double>(ClockLocal::now()-start).count()<deadline;};
  auto axis=h.basis.col(0);
  auto S=h.basis.rightCols<5>();
  auto get=[&](double u,const Strong& x) {
    auto t=r2_pose(pred,axis*u+S*x);
    auto s=ndt.fixed(cloud,t);
    ++calls;
    return R2Slot{u,s.native,int(s.associated),-1,t};
  };
  auto improve=[&](double u,Strong& v,double step,double limit,R2Slot best) {
    for(int j=0;j<5 && within();++j) {
      const Strong original=v;
      for(int sign:{-1,1}) {
        Strong z=original;
        z(j)=std::clamp(z(j)+sign*step,-limit,limit);
        if(z(j)==original(j)) continue;
        auto c=get(u,z);
        if(c.reward>best.reward){best=c;v=z;}
      }
    }
    return best;
  };
  Strong v=Strong::Zero();
  auto strong=get(0.,v);
  for(double s:{.04,.02,.01}) strong=improve(0.,v,s,.12,strong);
  std::vector<R2Slot> out;
  for(int i=0;i<21 && within();++i) {
    const double u=(i-10)*radius/10;
    Strong x=v;
    auto c=improve(u,x,.02,.12,get(u,x));
    if(c.support>=std::max<int>(24,cloud.size()/2))out.push_back(c);
  }
  if(bank==2 && radius>.51 && !out.empty()) {
    // Probe the runner-up information direction near the two strongest weak slots.
    auto seed=out;
    std::stable_sort(seed.begin(),seed.end(),[](const auto& a,const auto& b){return a.reward>b.reward;});
    for(int c=0;c<std::min(2,int(seed.size()));++c)for(double d:{-.16,.16}) {
      auto t=r2_pose(seed[c].t,h.basis.col(1)*d);
      auto s=ndt.fixed(cloud,t);++calls;
      if(s.associated>=std::max<int>(24,cloud.size()/2) && s.native>seed[c].reward) {
        auto i=std::find_if(out.begin(),out.end(),[&](const auto& a){return a.u==seed[c].u;});
        if(i!=out.end()&&s.native>i->reward)*i=R2Slot{seed[c].u,s.native,int(s.associated),-1,t};
      }
    }
  }
  // A deadline-truncated grid can omit a competing basin. Fall back.
  if(!within())return {};
  if(out.empty())return out;
  // Adjacent score slots sharing a discrete uphill basin are one mode.
  // Plateau ties point left, creating a deterministic acyclic assignment.
  for(std::size_t i=0;i<out.size();++i) {
    int j=i;
    while(true) {
      int next=j;
      if(j>0&&out[j].u-out[j-1].u<radius*.101 && out[j-1].reward>=out[next].reward)next=j-1;
      if(j+1<int(out.size())&&out[j+1].u-out[j].u<radius*.101 && out[j+1].reward>out[next].reward)next=j+1;
      if(j==next) break;
      j=next;
    }
    out[i].mode=j;
  }
  return out;
}

void reassign_modes(std::vector<R2Slot>& slots,double width) {
  for(int i=0;i<int(slots.size());++i) {
    int j=i;
    while(true) {
      int next=j;
      if(j>0&&slots[j].u-slots[j-1].u<=width&&slots[j-1].reward>=slots[next].reward)next=j-1;
      if(j+1<int(slots.size())&&slots[j+1].u-slots[j].u<=width&&slots[j+1].reward>slots[next].reward)next=j+1;
      if(j==next)break;
      j=next;
    }
    slots[i].mode=j;
  }
}
