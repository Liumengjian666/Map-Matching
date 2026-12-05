inline void bound_probe(Native& solver,const Cloud::Ptr& source,const V6& x,
                        const L5& S,const V6& w,const Bank& bank){
 const auto begin=Time::now();
 static Native coarse(solver.target_cloud(),2.f);
 coarse.setInputSource(source);
 struct Slot {double coarse;std::size_t id;};
 std::vector<Slot> order;
 for(std::size_t i=0;i<bank.slots.size();++i)
   order.push_back({coarse.scalar(bank.slots[i].x),i});
 if(t9::variant!="F1")
   std::stable_sort(order.begin(),order.end(),[](auto a,auto b){return a.coarse<b.coarse;});
 const auto best=std::min_element(bank.slots.begin(),bank.slots.end(),
                                 [](auto a,auto b){return a.cost<b.cost;});
 const std::size_t winner=std::distance(bank.slots.begin(),best);
 double incumbent=-std::numeric_limits<double>::infinity();
 for(std::size_t j=0;j<order.size();++j){
   const auto slot=order[j];
   const auto& candidate=bank.slots[slot.id];
   double upper=std::numeric_limits<double>::quiet_NaN();
   if(t9::variant!="F0")upper=solver.reachable_reward_upper(x+w*candidate.u,.10,64);
   const bool prune=t9::variant=="F0"?j>=3:upper<incumbent;
   if(!prune)incumbent=std::max(incumbent,-candidate.cost);
   std::cerr<<std::setprecision(17)<<"T9_BOUND,"<<t9::variant<<','<<candidate.u<<','<<slot.coarse<<','
            <<-candidate.cost<<','<<upper<<','<<prune<<','<<(slot.id==winner)<<','<<seconds(begin)<<'\n';
 }
}
