      const std::string mode=std::getenv("PAIR_MODE");
      const bool normal=std::getenv("PAIR_NORMAL")!=nullptr;
      auto half=[&](std::string tag,bool shadow){
        auto begin=Clock::now();
        const auto nf=fine_points.size(),n=chosen.size();
        auto ids=pairs::take(chosen,nf,std::stoul(tag.substr(1)),frame_number,normal,tag[0]=='P');
        bievr::Pointcloud halfset;
        halfset.resize(ids.size());
        size_t df=0;
        uint64_t digest=1469598103934665603ULL;
        for(size_t j=0;j<ids.size();++j){
          if(j&&ids[j]<=ids[j-1])throw std::logic_error("source order");
          df+=(ids[j]<nf);
          halfset[j]=chosen[ids[j]];
          digest=(digest^ids[j])*1099511628211ULL;
        }
        if(!shadow){
          fine_points.resize(df);coarse_points.resize(ids.size()-df);
          for(size_t j=0;j<df;++j)fine_points[j]=halfset[j];
          for(size_t j=df;j<ids.size();++j)coarse_points[j-df]=halfset[j];
          chosen=std::move(halfset);
        }
        const double extra=elapsedMs(begin);
        static std::ofstream log(std::string(std::getenv("PAIR_DIR"))+"/budget.csv");
        log<<std::setprecision(17)<<trace_stamp<<','<<frame_number<<','<<tag<<','<<n<<','<<nf<<','<<ids.size()<<','<<df<<','<<digest<<','<<extra;
        if(shadow){
          bievr::RegistrationConfig cfg;
          bievr::LsqRegistration solver(*map,halfset,cfg);
          const auto start=Clock::now();
          const auto pose=solver.computeTransformation(seed);
          log<<','<<elapsedMs(start)<<','<<solver.numEffectivePoints()<<','<<m2native::hashPoints(fine_points,coarse_points);
          for(int j=0;j<3;++j)log<<','<<pose.translation()[j];
          Eigen::Quaterniond q(pose.linear());
          for(int j=0;j<4;++j)log<<','<<q.coeffs()[j];
        }
        log<<'\n';
      };
      if(mode=="X"){
        if(std::set<size_t>{0,40,80,119,159,199}.count(frame_number))
          for(auto tag:{"R7","P7","P19","R19","R31","P31"})half(tag,true);
      }else if(mode!="A")half(mode,false);
