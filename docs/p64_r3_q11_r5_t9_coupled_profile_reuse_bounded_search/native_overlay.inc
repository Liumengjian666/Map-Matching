 double scalar(const V6& x) {
   if(!weights_.empty()) throw std::logic_error("T9 scalar requires unweighted source");
   t8p::Tick timer(t8p::Eval);
   update_moved(x);
   double reward=0.;
   std::vector<TargetGridLeafConstPtr> near;
   for(const auto& point:moved_){
     t8p::Tick query(t8p::Query,t8p::detail(t8p::Query),t8p::sample_period);
     target_cells_.getNeighborhoodAtPoint7(point,near);
     query.close();
     t8p::add(t8p::Queries);t8p::add(t8p::Leaves,near.size());
     double subtotal=0.;
     for(const auto* leaf:near){
       const Eigen::Vector3d q=Eigen::Vector3d(point.x,point.y,point.z)-leaf->getMean();
       const Eigen::Matrix<float,1,4> v(q.x(),q.y(),q.z(),0.f);
       Eigen::Matrix4f inv=Eigen::Matrix4f::Zero();
       inv.topLeftCorner<3,3>()=leaf->getInverseCov().cast<float>();
       const float slope=gauss_d2_;
       const float exponent=exp(-slope*v.dot(v*inv)*.5f);
       const float value=-gauss_d1_*exponent;
       const float gate=slope*exponent;
       if(gate>1.f || gate<0.f || gate!=gate) continue;
       subtotal+=value;
     }
     reward+=subtotal;
   }
   return -reward/input_->size();
 }
 double score_only(const V6& x) {
   return t9::scalar_trials() ? scalar(x) : evaluate(x,false).cost;
 }
 void setInputSource(const Cloud::ConstPtr& cloud) override {
   moved_valid_=false;
   pclomp::NormalDistributionsTransform<Point,Point>::setInputSource(cloud);
 }
 void update_moved(const V6& x) {
   if(t9::scalar_trials() && moved_valid_ && (moved_chart_.array()==x.array()).all()) return;
   t8p::Tick xform(t8p::Transform);
   pcl::transformPointCloud(*input_,moved_,transform(x));
   moved_chart_=x;
   moved_valid_=true;
 }
 unsigned changed_leaves(const V6& a,const V6& b) {
   Cloud first,second;
   pcl::transformPointCloud(*input_,first,transform(a));
   pcl::transformPointCloud(*input_,second,transform(b));
   unsigned changed=0;
   std::vector<TargetGridLeafConstPtr> left,right;
   for(std::size_t i=0;i<first.size();++i){
     target_cells_.getNeighborhoodAtPoint7(first[i],left);
     target_cells_.getNeighborhoodAtPoint7(second[i],right);
     changed+=left!=right;
   }
   return changed;
 }
