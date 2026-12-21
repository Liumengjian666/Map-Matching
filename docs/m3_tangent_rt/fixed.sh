source config.sh
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
f=../../run/fixedbuild
mkdir -p "$f"
cp "$b"/{compile,link,mix.o,bridge.h,motion.hpp,ls.o} "$f/"
python3 - <<'PY'
from pathlib import Path
s=Path('../../run/build/causal.cpp').read_text()
s=s.replace('int frame=0,searches=0;', 'int frame=0,searches=0;std::ifstream hist(getenv("REPLAY"));')
s=s[:s.index('    const auto io=Clock::now();')]+"""
    int idx;Pose pred,post;
    std::getline(hist,line);std::replace(line.begin(),line.end(),',',' ');std::istringstream inp(line);inp>>idx;
    for(auto v:{&pred,&dispatch->saved,&post})for(int j=0;j<16;j++)inp>>(*v)(j/4,j%4);
    need(idx==frame&&bool(inp),"history");
    uint64_t mid,last;Eigen::Vector3d w;
    need(bool(rate>>mid>>last>>w.x()>>w.y()>>w.z())&&mid==ns&&last<=mid,"time");
    if(frame==0||frame==stop/2||frame==stop-1){
     auto scan=correct63(load(dir/scan_file),dir/(scan_file+".time"),tracker.logged_mean(),w,desk,ns,last,false);
     for(int off=0;off<2;off++){
      if(off)setenv("OMIT_TANGENT","1",1);else unsetenv("OMIT_TANGENT");
      Pose ans;auto z=align8(&scan->front().x,scan->size(),sizeof(Point)/4,pred.data(),ans.data());
      need(ans.allFinite()&&std::abs(ans.block<3,3>(0,0).determinant()-1)<.001,"pose");
      states<<frame<<' '<<off<<' '<<ns;pose_csv(states,pred);pose_csv(states,ans);states<<std::endl;
     }
    }
    dispatch->prefix=true;
    tracker.decision_hook=[&](const Pose& init,Pose&){need((init-pred).cwiseAbs().maxCoeff()<1e-5,"prediction");return true;};
    tracker.correct(stamp,dummy);
    need((tracker.matrix()-post).cwiseAbs().maxCoeff()<1e-5,"posterior");
""" +s[s.rindex('    ++frame;'):]
Path('../../run/fixedbuild/causal.cpp').write_text(s)
PY
bash "$f/compile" "$f"
bash "$f/link" "$f"
sha256sum "$b"/{driver.o,ls.cpp,ls.o,mix.o,causal,freeze} "$f"/{causal.cpp,causal} >BUILD.sha256
