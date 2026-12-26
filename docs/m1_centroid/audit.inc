  if(std::getenv("REPLAY85")){
   control::raw=keys;
   auto base=control::select(keys.size(),seed,frame);
   struct Record{int n=0,b=0,p=0;Eigen::Vector3d all=Eigen::Vector3d::Zero(),old=all,now=all;};
   std::map<int,Record> cells;
   for(size_t i=0;i<keys.size();++i){
    auto &r=cells[balance::parent(keys[i])];
    auto x=(*all)[i].getVector3fMap().cast<double>().eval();
    ++r.n;r.all+=x;
    if(std::binary_search(base.ids.begin(),base.ids.end(),int(i))){++r.b;r.old+=x;}
    if(std::binary_search(pick.ids.begin(),pick.ids.end(),int(i))){++r.p;r.now+=x;}
   }
   double sb=0,sp=0;int count=0;
   for(auto &entry:cells){
    auto &r=entry.second;need(r.p==r.b&&std::abs(2*r.p-r.n)<=1,"same quota");
    if(!r.p)continue;
    ++count;sb+=(r.old/r.b-r.all/r.n).squaredNorm();sp+=(r.now/r.p-r.all/r.n).squaredNorm();
   }
   std::cout<<"CENTROID "<<frame<<" "<<count<<" "<<std::setprecision(17)<<sb<<" "<<sp<<" "<<base.digest<<" "<<pick.digest<<std::endl;
  }
