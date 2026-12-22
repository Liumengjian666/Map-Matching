    if(replay){
     std::string row85;need(bool(std::getline(prior,row85)),"replay row");
     std::replace(row85.begin(),row85.end(),',',' ');
     std::istringstream in(row85);int idx;Pose p0,p1;
     in>>idx;
     for(auto ptr:{&p0,&dispatch->saved,&p1})for(int j=0;j<16;j++)in>>(*ptr)(j/4,j%4);
     need(bool(in)&&idx==frame,"row");
     uint64_t mid,last;Eigen::Vector3d w;
     need(bool(rate>>mid>>last>>w.x()>>w.y()>>w.z())&&mid==ns&&last<=mid,"time");
     if(frame==0||frame==stop/2||frame==stop-1){
      auto scan=early85(load(dir/scan_file),dir/(scan_file+".time"),tracker.logged_mean(),w,desk,ns,last,true,seed85,frame);
      Pose ans;
      auto z=align8(&scan->front().x,scan->size(),sizeof(Point)/4,p0.data(),ans.data());
      need(ans==dispatch->saved&&z.hits>=250,"fixed match");
      frames<<id<<','<<frame<<','<<ns<<','<<last_imu<<','<<scan->size()<<",1,"<<z.it<<','<<z.hits<<std::endl;
     }
     dispatch->prefix=true;
     tracker.decision_hook=[&](const Pose& init,Pose&){need(init==p0,"prediction");return true;};
     tracker.correct(stamp,dummy);need(tracker.matrix()==p1,"posterior");
     ++frame;continue;
    }
