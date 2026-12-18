from pathlib import Path
h=Path.home()/'m4_handoff_ws/docs/m4_state_handoff'
r=Path('../../run')
s=(h/'localizer.cpp').read_text()
assert s.count('bievr::LsqRegistration solve(*map,chosen);')==1
s=s.replace('bievr::LsqRegistration solve(*map,chosen);','''bievr::RegistrationConfig cfg;
      cfg.img_jacobian=std::getenv("OMIT_TANGENT")==nullptr;
      if(frame_number==0 && std::getenv("FIRST_AUDIT")){
        std::map<std::array<double,3>,size_t> ids;
        auto key3=[](const bievr::Point& p){return std::array<double,3>{p.x(),p.y(),p.z()};};
        for(size_t i=0;i<high.size();++i)
          if(!ids.emplace(key3(high[i]),i).second) throw std::runtime_error("duplicate source");
        std::ofstream o(std::getenv("FIRST_AUDIT"));
        o<<"id,hash,valid,x,y,r,n0,n1,n2,n3,n4,n5,delta_norm\\n"<<std::setprecision(17);
        for(size_t i=0;i<chosen.size();++i){
          bievr::Point p=chosen[i],w=seed*p;
          auto hash=map->hashIndex(w);
          auto v=map->getVoxel(hash);
          if(!v && map->nearestVoxel(w,hash))v=map->getVoxel(hash);
          o<<ids.at(key3(p))<<','<<hash;
          double I=0,u=0,z=0,inv=map->inv_px_size;
          bievr::Point a=bievr::Point::Zero();
          if(v)a=v->T_C_W_*w;
          if(!v||!bievr::sampleValueAndGradient(v,a.x()*inv,a.y()*inv,I,u,z)){
            o<<",0,0,0,0,0,0,0,0,0,0,0\\n";continue;
          }
          Eigen::Matrix<double,3,6> J;
          J.rightCols<3>()=v->T_C_W_.linear()*seed.linear();
          J.leftCols<3>()=-J.rightCols<3>()*bievr::skew(p);
          o<<",1,"<<a.x()*inv<<','<<a.y()*inv<<','<<a.z()-I;
          for(int j=0;j<6;++j)o<<','<<J(2,j);
          o<<','<<(cfg.img_jacobian?(inv*(u*J.row(0)+z*J.row(1))).norm():0.)<<'\\n';
        }
      }
      bievr::LsqRegistration solve(*map,chosen,cfg);''')
(r/'ablate.cpp').write_text(s)
b=(h/'build.sh').read_text().replace('root=$PWD','root=$HOME/m4_handoff_ws').replace('cd "$(dirname "$0")/../.."','cd "$(dirname "$0")/.."').replace('"$docs/localizer.cpp"','run/ablate.cpp')
(r/'compile.sh').write_text(b)
