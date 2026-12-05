inline bool prefilter(const t10::Spectrum& shape,bool converged){
 return !converged || !shape.valid || t10::native.hits<250 || shape.ratio<.08;
}

inline void selective(Native& solver,const V6& x,const L5& S,const V6& w,Bank& bank){
 const auto allowed=t4::modes(bank.slots);
 std::vector<std::pair<double,std::size_t>> order;
 for(auto index:allowed){
   const auto& entry=bank.slots.at(index);
   double merit=entry.cost;
   if(t10::profile_arm=="E5"){
     const auto evaluation=solver.evaluate(entry.x);
     const M5 H=S.transpose()*evaluation.h*S;
     const V5 g=S.transpose()*evaluation.g;
     Eigen::LLT<M5> chol((H+H.transpose())*.5);
     merit-=chol.info()==Eigen::Success
           ? .5*g.dot(chol.solve(g)) : 1.;
   }
   order.emplace_back(merit,index);
 }
 std::stable_sort(order.begin(),order.end());
 for(std::size_t k=0;k<std::min<std::size_t>(2,order.size());++k){
   auto& entry=bank.slots[order[k].second];
   const V6 center=x+w*entry.u;
   const auto fit=solver.profile(center,S);
   if(fit.e.cost<=entry.cost){
     entry.x=center+S*fit.delta;
     entry.cost=fit.e.cost;
     entry.kkt=fit.kkt;
   }
 }
}
