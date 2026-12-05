inline Bank reuse(Native& solver,const V6& x,const L5& S,const V6& w,double h0,double sigma){
 Bank bank;bank.sigma=sigma;
 const auto start=Time::now();
 const int n=std::min(11,int(std::ceil(h0/.2-1e-10)));
 const auto anchor=solver.profile(x,S);
 bank.slots.push_back({0,anchor.e.cost,anchor.kkt,x+S*anchor.delta});
 for(int sign:{-1,1}){
   auto previous=anchor;
   V6 last=bank.slots.front().x;
   double anchor_u=0.;
   for(int k=1;k<=11;++k){
     const double u=sign*k*.2;
     const V6 center=x+u*w;
     V5 guess=previous.delta;
     double coupling=0.;
     if(t9::variant=="E2"||t9::variant=="E3"){
       const M5 H=S.transpose()*previous.e.h*S;
       const V5 cross=S.transpose()*previous.e.h*w;
       coupling=cross.norm();
       const double mu=Eigen::SelfAdjointEigenSolver<M5>(H,Eigen::EigenvaluesOnly).eigenvalues()(0);
       const M5 regular=H+std::max(0.,.02-mu)*M5::Identity();
       const V5 update=regular.ldlt().solve(-S.transpose()*previous.e.g-cross*(u-anchor_u));
       if(update.allFinite())guess=(guess+update).cwiseMin(.12).cwiseMax(-.12);
     }
     const V6 prediction=center+S*guess;
     const double cost=solver.scalar(prediction);
     const bool edge=guess.cwiseAbs().maxCoeff()>=.12-1e-8;
     const bool rebuild=t9::variant=="E1"||t9::variant=="E2"||
                        (t9::variant=="E3"&&(edge||k%3==0||cost<previous.e.cost));
     if(rebuild){
       previous=solver.profile(center,S,guess);anchor_u=u;
     }
     const V6 final=rebuild ? (center+S*previous.delta).eval() : prediction;
     if(t9::audit()){
       const auto reference=solver.profile(center,S);
       std::cerr<<"T9_PROFILE,"<<t9::variant<<','<<u<<','<<coupling<<','<<rebuild<<','<<edge<<','
                <<(guess-reference.delta).norm()<<','<<solver.changed_leaves(last,final)<<','
                <<(cost-reference.e.cost)<<','<<(final-center-S*reference.delta).norm()<<'\n';
     }
     last=final;
     bank.slots.push_back({u,rebuild?previous.e.cost:cost,rebuild?previous.kkt:0.,final});
   }
 }
 std::sort(bank.slots.begin(),bank.slots.end(),[](const auto& a,const auto& b){return a.u<b.u;});
 const auto l=bank.slots.begin()+11-n, r=bank.slots.begin()+11+n;
 bank.outward=l->cost<(l+1)->cost||r->cost<(r-1)->cost;
 const bool competitive=l->cost<=.90*anchor.e.cost||r->cost<=.90*anchor.e.cost;
 bank.extended=n<11&&(bank.outward||competitive);
 if(!bank.extended)bank.slots=std::vector<Candidate>(l,r+1);
 bank.radius=std::abs(bank.slots.front().u);
 bank.t0=seconds(start);
 return bank;
}
inline void audit_scores(Native& solver,const V6& x,const L5& S,const V6& w,const Bank& bank){
 std::mt19937 rng(9029);
 std::uniform_real_distribution<double> box(-.12,.12), interval(-bank.radius,bank.radius);
 unsigned index=0;
 const auto sample=[&](const V6& pose,const char* type){
   auto begin=Time::now();
   const auto native=solver.evaluate(pose,false);
   const double original_s=seconds(begin);
   begin=Time::now();
   const double scalar=solver.scalar(pose);
   const double scalar_s=seconds(begin);
   std::cerr<<std::setprecision(17)<<"T9_SCORE,"<<index++<<','<<type<<','<<native.cost<<','
            <<scalar<<','<<original_s<<','<<scalar_s<<'\n';
 };
 for(const auto& candidate:bank.slots)sample(candidate.x,"slot");
 for(int i=0;i<16;++i){
   V5 beta;for(int j=0;j<5;++j)beta[j]=box(rng);
   sample(x+interval(rng)*w+S*beta,"random");
 }
}
