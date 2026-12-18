      auto run_keep=[&](char which){
        bievr::Keep k{which,std::vector<bievr::Candidate>(chosen.size())};
        k.query=[&](const Eigen::Vector3d& w){
          std::vector<exclusive::Grid::LeafConstPtr> leaves;
          const auto h=native.split_index->query(w,leaves).surf;
          bievr::Plane p;
          if(h)p={h->normal,h->mean,std::min(.10,2.*std::sqrt(h->values[0])),&h->reps};
          return p;
        };
        for(size_t i=0;i<fine_points.size();++i)
          if((chosen[i]-fine_points[i]).squaredNorm()!=0)throw std::runtime_error("prefix");
        bievr::MatchTrace tr;
        bievr::ObservedRegistration solve(*map,chosen,config);
        solve.dense_size=fine_points.size();
        solve.trace=&tr;
        solve.keep=&k;
        const auto fit=solve.computeTransformation(seed);
        if(!fit.matrix().allFinite())throw std::runtime_error("invalid endpoint");
        double fd=0;
        if(mode=='X')for(auto i:k.chosen){
          const auto& plane=k.rows[i].h;
          Eigen::Vector3d n=seed.linear().transpose()*plane.n;
          Eigen::Matrix<double,6,1> j;
          j<<chosen[i].cross(n),n;
          for(int a=0;a<6;++a){
            auto f=[&](double e){
              Eigen::Vector3d p=chosen[i];
              if(a<3)p=Eigen::AngleAxisd(e,Eigen::Vector3d::Unit(a))*p;
              else p[a-3]+=e;
              return plane.n.dot(seed*p-plane.mu);
            };
            fd=std::max(fd,std::abs(j[a]-(f(1e-6)-f(-1e-6))/2e-6));
          }
        }
        static std::ofstream out(std::string(std::getenv("SPLIT_DIR"))+"/choice.csv");
        out<<std::setprecision(17)<<trace_stamp<<','<<frame_number<<','<<which<<','<<k.axis.state<<','<<k.dense_hits<<','<<k.eligible<<','<<k.chosen.size()<<','<<k.diff<<','<<k.bad<<','<<fd<<','<<tr.size<<','<<m2native::hashPoints(fine_points,coarse_points);
        for(int a=0;a<3;++a)out<<','<<fit.translation()[a];
        out<<','<<solve.numEffectivePoints()<<'\n';
        static std::ofstream end(std::string(std::getenv("SPLIT_DIR"))+"/end.csv");
        end<<std::setprecision(17)<<trace_stamp<<','<<frame_number<<','<<which<<','<<k.chosen.size()<<','<<k.terminal<<','<<k.accepted<<','<<k.initial<<','<<k.final_cost<<','<<(fit.translation()-seed.translation()).norm()<<'\n';
        if(mode=='X'){
          static std::ofstream log(std::string(std::getenv("SPLIT_DIR"))+"/steps.csv");
          for(const auto& t:k.attempts)
            log<<std::setprecision(17)<<frame_number<<','<<which<<','<<k.chosen.size()<<','<<t.current<<','<<t.support<<','<<t.common<<','<<t.shared<<','<<t.penalty<<','<<t.recovery<<','<<t.fine_gain()<<','<<t.y0<<','<<t.yi<<','<<t.pred<<','<<t.decision(k.chosen.size())<<'\n';
        }
        stats.effective=solve.numEffectivePoints();
        final_transformation_=fit.matrix().cast<float>();
      };
      if(mode=='B'||mode=='C')run_keep(mode);
      else{
        if(mode=='X'&&std::set<size_t>{0,40,80,119,159,199}.count(frame_number)){
          run_keep('B');run_keep('C');
        }
        bievr::LsqRegistration solve(*map,chosen,config);
        const auto fit=solve.computeTransformation(seed);
        final_transformation_=fit.matrix().cast<float>();
        static std::ofstream end(std::string(std::getenv("SPLIT_DIR"))+"/end.csv");
        end<<std::setprecision(17)<<trace_stamp<<','<<frame_number<<','<<which<<','<<k.chosen.size()<<','<<k.terminal<<','<<k.accepted<<','<<k.initial<<','<<k.final_cost<<','<<(fit.translation()-seed.translation()).norm()<<'\n';
        if(mode=='X'){
          static std::ofstream log(std::string(std::getenv("SPLIT_DIR"))+"/steps.csv");
          for(const auto& t:k.attempts)
            log<<std::setprecision(17)<<frame_number<<','<<which<<','<<k.chosen.size()<<','<<t.current<<','<<t.support<<','<<t.common<<','<<t.shared<<','<<t.penalty<<','<<t.recovery<<','<<t.fine_gain()<<','<<t.y0<<','<<t.yi<<','<<t.pred<<','<<t.decision(k.chosen.size())<<'\n';
        }
        stats.effective=solve.numEffectivePoints();
      }
