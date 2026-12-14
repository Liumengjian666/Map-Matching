// Only the history prefix supplies an archived measurement. During each window
// the original matcher receives the scan and the current independent prediction.
struct Dispatch : pcl::Registration<Point,Point> {
  bool prefix=true;
  Pose saved;
  pcl::Registration<Point,Point>::Ptr actual;
  void computeTransformation(Cloud& output,const Pose& init) override{
    if(prefix){ final_transformation_=saved; return; }
    actual->setInputSource(input_);
    actual->align(output,init);
    final_transformation_=actual->getFinalTransformation();
  }
};
int main(int argc,char**argv){
 try{
  need(argc==6,"data map arm offset dest");
  fs::path dir=argv[1],out=argv[5];
  std::string arm=argv[3];int sign=std::stoi(argv[4]);
  need(fs::create_directory(out)&&std::abs(sign)<=1,"output or offset");
  const auto t0=Clock::now();
  auto target=load(argv[2]);
  Scale* native=nullptr;Mix8* mix=nullptr;
  auto* dispatch=new Dispatch;
  pcl::Registration<Point,Point>::Ptr registration(dispatch);
  dispatch->setInputTarget(target);
  if(arm=="A"){
   native=new Scale(target,1,35);dispatch->actual.reset(native);
  }else{
   need(arm=="H0c"||arm=="H1c","arm");
   build8(&target->front().x,target->size(),sizeof(Point)/4,arm=="H1c",argv[5]);
   mix=new Mix8;mix->setInputTarget(target);mix->setMaximumIterations(35);
   dispatch->actual.reset(mix);
  }
  std::ofstream receipt(out/"receipt");
  receipt<<std::setprecision(17)<<elapsed(t0)<<' ';
  auto frames=file(out/"frames.csv","window,frame,stamp,imu,points,valid,iter,hits,fine,load_ms,match_ms,total_ms,px,py,pz,mx,my,mz,x,y,z,qx,qy,qz,qw");
  std::ofstream states(out/"states");states<<std::setprecision(17);
  std::ifstream wins("WINDOWS.csv");std::string line;std::getline(wins,line);
  Cloud::Ptr dummy(new Cloud);dummy->resize(1);dummy->front().getVector3fMap().setZero();
  double worst=0,prefix_s=0;
  while(std::getline(wins,line)){
   std::replace(line.begin(),line.end(),',',' ');
   std::istringstream row(line);
   int id,begin,stop,n;uint64_t start_ns;
   Eigen::Vector3f axis=Eigen::Vector3f::Zero();
   need(bool(row>>id>>begin>>stop>>start_ns>>n>>axis.x()>>axis.y()),"window");
   const auto ts=Clock::now();
   std::ifstream saved("../../run/prefix");
    std::ifstream anchor(dir/"anchor.tsv"),scans(dir/"scans.tsv"),imu(dir/"imu.tsv");
    Eigen::Vector3f seed;float yaw;
    need(bool(anchor>>seed.x()>>seed.y()>>seed.z()>>yaw)&&scans&&imu,"missing sensor/anchor");
    Eigen::Quaternionf orientation(Eigen::AngleAxisf(yaw/deg,Eigen::Vector3f::UnitZ()));
    float qx,qy,qz,qw;
    if(anchor>>qx>>qy>>qz>>qw) orientation=Eigen::Quaternionf(qw,qx,qy,qz).normalized();
    hdl_localization::PoseEstimator tracker(registration,seed,
       orientation,0.0);
    std::uint64_t ns=0,imu_ns=0,last_imu=0,last_scan=0;
    Eigen::Vector3f acc,gyro;
    auto read_imu=[&](){return bool(imu>>imu_ns>>acc.x()>>acc.y()>>acc.z()>>gyro.x()>>gyro.y()>>gyro.z());};
    bool has_imu=read_imu();int frame=0,searches=0;
 std::string scan_file;
 while(frame<stop&&scans>>ns>>scan_file){
    auto t=Clock::now();
    need(ns>last_scan,"scan order");last_scan=ns;
    while(has_imu&&imu_ns<=ns){
     need(imu_ns>last_imu,"imu order");ros::Time u;u.fromNSec(imu_ns);
     tracker.predict(u,acc,gyro);last_imu=imu_ns;has_imu=read_imu();
    }
    ros::Time stamp;stamp.fromNSec(ns);
    dispatch->prefix=frame<begin;tracker.direction_action='N';
    if(dispatch->prefix){
     uint64_t stamp0;int committed,npoints;Pose old_pred,old_post;
     saved>>stamp0>>committed>>npoints;
     for(Pose* p:{&old_pred,&dispatch->saved,&old_post})
      for(int k=0;k<16;++k)saved>>(*p)(k/4,k%4);
     need(bool(saved)&&stamp0==ns,"prefix time");
     tracker.decision_hook=[&](const Pose& init,Pose& update){
      worst=std::max(worst,double((init-old_pred).cwiseAbs().maxCoeff()));return committed!=0;
     };
     tracker.correct(stamp,dummy);
     worst=std::max(worst,double((tracker.matrix()-old_post).cwiseAbs().maxCoeff()));
     need(worst<=1e-5,"prefix mismatch");
     ++frame;continue;
    }
    if(frame==begin){
     need(ns==start_ns,"start");
     const auto mean=tracker.logged_mean();const auto cov=tracker.covariance();
     need(mean.size()==16&&cov.rows()==16&&cov.cols()==16&&cov.allFinite()&&mean.allFinite(),"state");
     tracker.research_translate_mean(sign*axis);
     const auto after=tracker.logged_mean();
     need(after.tail(13)==mean.tail(13)&&tracker.covariance()==cov,"non-position changed");
     states<<id<<' '<<ns<<' '<<last_imu<<' '<<tracker.last_correction_time().toNSec()<<' '<<tracker.map_updates;
     for(int k=0;k<16;k++)states<<' '<<mean[k];
     for(int k=0;k<256;k++)states<<' '<<cov.data()[k];
     for(int k=0;k<3;k++)states<<' '<<after[k];
     states<<std::endl;prefix_s+=elapsed(ts);
    }
    const auto io=Clock::now();auto raw=load(dir/scan_file);const double ld=elapsed(io);
    auto scan=downsample(raw);int hits=0;
    Pose pred,obs;
    tracker.decision_hook=[&](const Pose& init,Pose& update){
     pred=init;obs=update;need(pred.allFinite()&&obs.allFinite(),"nonfinite match");
     hits=native?native->support(*scan,update):mix->last.hits;
     return native?native->valid(update,hits):hits>=250&&std::abs(update.block<3,3>(0,0).determinant()-1)<.001;
    };
    auto prev=tracker.map_updates;auto tm=Clock::now();
    tracker.correct(stamp,scan);
    double ms=elapsed(tm)*1000;
    auto post=tracker.matrix();int upd=tracker.map_updates-prev;
    need(upd<=1&&post.allFinite(),"post");
    Eigen::Quaternionf q(post.block<3,3>(0,0));
    double total=elapsed(t)*1000;
    frames<<id<<','<<frame<<','<<ns<<','<<last_imu<<','<<scan->size()<<','<<upd<<','<<(native?native->getFinalNumIteration():mix->last.it)<<','<<hits<<','<<(native?0:mix->last.fine)<<','<<ld*1000<<','<<ms<<','<<total;
    for(auto p:{pred,obs,post})for(int k=0;k<3;k++)frames<<','<<p(k,3);
    frames<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';
    if(arm=="H0c"&&sign==0){
      static std::ofstream check(out/"zero");check<<std::setprecision(17)<<frame;
      for(auto p:{pred,obs,post})pose_csv(check,p);
      check<<'\n';
    }
    ++frame;
   }
   need(frame==stop,"truncated");
  }
  receipt<<prefix_s<<' '<<worst<<'\n';
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
#endif
