 // A coverage-only enclosure. The gate limits every accepted exponent even if
 // a finite-precision quadratic form rounds below zero.
 double reachable_reward_upper(const V6& center,double weak_half_width,std::size_t point_budget) {
   update_moved(center);
   const double max_term=(-gauss_d1_)/double(float(gauss_d2_))*(1.+2e-6);
   const double universal=7.*max_term;
   double reward=universal*(input_->size()-std::min(input_->size(),point_budget));
   std::vector<TargetGridLeafConstPtr> leaves, reachable;
   for(std::size_t i=0;i<std::min(input_->size(),point_budget);++i){
     const auto& p=moved_[i];
     const double norm=input_->at(i).getVector3fMap().cast<double>().norm();
     // Componentwise .12 strong translations and Euler-angle changes of
     // .12/5 rad. Triangle bound includes the runtime float transformation.
     const double rho=weak_half_width+std::sqrt(2.)*.12+.072*norm
                     +1e-4*(1.+norm+center.head<3>().norm());
     const Eigen::Vector3d pos(p.x,p.y,p.z);
     const auto lo=(pos.array()-rho).floor().cast<int>().eval();
     const auto hi=(pos.array()+rho).floor().cast<int>().eval();
     if((hi-lo+1).prod()>64){reward+=universal;continue;}
     reachable.clear();
     for(int a=lo.x();a<=hi.x();++a)
       for(int b=lo.y();b<=hi.y();++b)
         for(int c=lo.z();c<=hi.z();++c){
           Point middle;middle.x=a+.5f;middle.y=b+.5f;middle.z=c+.5f;
           target_cells_.getNeighborhoodAtPoint7(middle,leaves);
           t8p::add(t8p::Queries);
           for(auto leaf:leaves)
             if(std::find(reachable.begin(),reachable.end(),leaf)==reachable.end()) reachable.push_back(leaf);
         }
     reward+=std::min<std::size_t>(7,reachable.size())*max_term;
   }
   return (reward+1e-9*input_->size())/input_->size();
 }
 Cloud::ConstPtr target_cloud() const {return target_;}
