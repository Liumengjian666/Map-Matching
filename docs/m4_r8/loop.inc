 std::string scan_file;
 while(frame<count&&scans>>ns>>scan_file){
   need(ns>last_scan,"order");last_scan=ns;
   auto start=Clock::now();int imu_n=0;
   while(has_imu&&imu_ns<=ns){
    need(imu_ns>last_imu,"imu order");ros::Time t;t.fromNSec(imu_ns);
    tracker.predict(t,acc,gyro); last_imu=imu_ns;++imu_n;has_imu=read_imu();
   }
   auto t1=Clock::now();auto raw=load(dir/scan_file);double ld=elapsed(t1)*1000;
   auto scan=downsample(raw);ros::Time stamp;stamp.fromNSec(ns);
   Pose pred=tracker.matrix(),base=pred;
   int before=tracker.map_updates;
   tracker.direction_action='N';
   tracker.decision_hook=[&](const Pose& initial,Pose& update){
     pred=initial;base=update;
     return update.allFinite()&&std::abs(update.block<3,3>(0,0).determinant()-1)<.001&&m->last.hits>=250;
   };
   tracker.correct(stamp,scan);
   Pose post=tracker.matrix();auto a=m->last;
   int upd=tracker.map_updates-before;need(upd==int(a.hits>=250)&&post.allFinite(),"update");
   double total=elapsed(start);
   write(frame,ns,scan->size(),upd,ld,total*1000);
   poses<<frame<<','<<ns<<','<<last_imu<<','<<imu_n<<','<<a.it<<','<<upd<<",nan,"<<scan->size()<<','<<a.hits<<','<<upd<<','<<tracker.last_correction_time().toNSec()<<",nan,"<<a.ms/1000<<','<<total;
   pose_csv(poses,pred);pose_csv(poses,base);pose_csv(poses,post);poses<<std::endl;
   ++frame;
 }
 need(frame==count,"incomplete");
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}
#endif
