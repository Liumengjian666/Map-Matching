"""Generate T10 on the reproducible T9 snapshot without editing historical workspaces."""
from pathlib import Path
import sys

build = Path(sys.argv[1])
repo = Path(__file__).resolve().parent


def patch(name, replacements):
    path = build / name
    body = path.read_text()
    for original, replacement in replacements:
        if body.count(original) != 1:
            raise ValueError(f"{name}: failed to identify {original!r}")
        body = body.replace(original, replacement)
    path.write_text(body)


patch("pclomp/ndt_omp_impl.hpp", [
    ("  score = computeDerivatives (score_gradient, hessian, output, p);",
     """  score = computeDerivatives (score_gradient, hessian, output, p);
  if(t10::native.solver==this){
    t10::native.h=hessian;t10::native.chart=p;t10::native.valid=true;
  }"""),
    ("    p = p + delta_p;", """    p = p + delta_p;
    if(t10::native.solver==this){
      t10::native.h=hessian;t10::native.chart=p;t10::native.valid=true;
    }"""),
    ("\treturn (score);", """  if(t10::native.solver==this)
    t10::native.hits=std::count_if(scores.begin(),scores.end(),[](double value){return value>0.;});
  return (score);"""),
])
patch("fine_online.hpp", [
    (" unsigned count=0;", " unsigned count=0;\n Eigen::Vector3d eigen=Eigen::Vector3d::Zero();"),
    (" r.ratio=std::max(0.,eigen.eigenvalues()[0]/eigen.eigenvalues().sum());",
     " r.eigen=eigen.eigenvalues();\n r.ratio=std::max(0.,eigen.eigenvalues()[0]/eigen.eigenvalues().sum());"),
])
patch("recovery.hpp", [
    ("inline Result decide_once(", (repo / "decision.inc").read_text() + "\ninline Result decide_once("),
    (""" const auto stats=[&](){t8p::Phase phase(t8p::Detection);auto small=voxel(raw,.20);return geometry(*small,base,fine.pairs(*small,base));}();
 z.det_s=seconds(start);z.ratio=stats.ratio;z.axis=stats.axis;z.geometry_hits=stats.count;
 z.trigger=z.ratio<.05&&stats.count>=250;
 if(!z.trigger&&arm!='B')return z;""",
     """ const auto shape=t10::native_spectrum();
 const bool suspicious=prefilter(shape,t10::risk.converged);
 const bool check_fine=arm!='D'||t10::screen_arm=="B0"||(t10::screen_arm=="B2"&&suspicious)||
                      (t10::screen_arm=="B1"&&!shape.valid);
 FineStats stats;
 if(check_fine||t10::audit){
   t8p::Phase phase(t8p::Detection);
   auto small=voxel(raw,.20);
   stats=geometry(*small,base,fine.pairs(*small,base));
 }
 const bool physical=stats.ratio<.05&&stats.count>=250;
 z.ratio=check_fine?stats.ratio:shape.ratio;
 z.axis=check_fine?stats.axis:shape.axis;
 z.geometry_hits=check_fine?stats.count:t10::native.hits;
 const bool weak_detected=check_fine?physical:t10::screen_arm=="B1"&&suspicious;
 if(arm=='D'){
   z.trigger=t10::risk.detect_event(weak_detected,z.axis,(base.block<3,1>(0,3)-pred.block<3,1>(0,3)).cast<double>(),cov);
   std::cerr<<std::setprecision(17)<<"T10_SCREEN,"<<t10::screen_arm<<','<<t10::risk_arm<<','
     <<t10::profile_arm<<','<<shape.valid<<','<<suspicious<<','<<check_fine<<','<<weak_detected<<','<<physical<<','
     <<shape.ratio<<','<<stats.ratio<<','<<std::abs(shape.axis.dot(stats.axis))<<','
     <<shape.eigen[0]<<','<<shape.eigen[1]<<','<<shape.eigen[2]<<','
     <<stats.eigen[0]<<','<<stats.eigen[1]<<','<<stats.eigen[2]<<','
     <<t10::native.hits<<','<<stats.count<<','<<t10::risk.state<<','<<t10::risk.reason<<','
     <<t10::risk.innovation<<','<<t10::risk.normalized<<','<<t10::risk.score_drop<<','<<t10::risk.support_drop
     <<','<<seconds(start)<<'\\n';
 }else z.trigger=physical;
 z.det_s=seconds(start);
 if(!z.trigger&&arm!='B')return z;"""),
    ("{ t8p::Phase phase(t8p::Modes); z.modes=peaks(solver,x,S,w,z.bank); }",
     """{ t8p::Phase phase(t8p::Modes);
     if(t10::profile_arm=="E4"||t10::profile_arm=="E5")
       selective(solver,x,S,w,z.bank);
     z.modes=peaks(solver,x,S,w,z.bank);
   }"""),
    ("   center=z.modes[z.winner].x;", """   center=z.modes[z.winner].x;
   if(arm=='D'&&t10::risk.probe&&
      (z.winner==0||z.modes.front().cost-z.modes[z.winner].cost<.01)){
     z.state="PROBE_NO_COMPETITIVE_MODE";
     return z;
   }"""),
    (' if(t9::variant!="E3"||std::getenv', """ if(arm=='D'&&result.trigger)
   t10::risk.completed(result.admitted&&result.switched,result.modes.size()>1,result.admitted);
 if(t9::variant!="E3"||std::getenv"""),
])
patch("causal.cpp", [
    ("    pcl::Registration<Point,Point>::Ptr registration(ndt);",
     "    pcl::Registration<Point,Point>::Ptr registration(ndt);\n    t10::native.solver=ndt;"),
    ("      tracker.direction_action='N';", "      tracker.direction_action='N';\n      t10::native.valid=false;"),
    ("""        { t8p::Phase phase(t8p::Diagnostics); base_score=ndt->fixed(*scan,base,&native_points);
        ndt->oracle(scan,base,1,&native_h); }
        if(t5_mode){""",
     """        if(!t10::light_diagnostics||!t5_mode){
          t8p::Phase phase(t8p::Diagnostics);
          base_score=ndt->fixed(*scan,base,&native_points);
          ndt->oracle(scan,base,1,&native_h);
        }else{
          base_score.associated=t10::native.hits;
          base_score.native=probability*scan->size();
          native_h=t10::native.h;
        }
        if(t5_mode){
          t10::risk.observe(probability,
                            double(t10::native.hits)/std::max<std::size_t>(1,scan->size()),converged);"""),
    ("""            event<<z.state<<' '<<z.final_check<<' '<<(z.admitted&&z.switched)<<'\\n';""",
     """            event<<z.state<<' '<<z.final_check<<' '<<(z.admitted&&z.switched)
                 <<' '<<t10::risk.state<<' '<<t10::risk.reason<<'\\n';"""),
])

patch("causal.cpp", [
    ('''          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");''',
     '''          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");
          if(std::getenv("T4_VISUALIZE")){
            std::ofstream risk_file(out/("t10_risk_"+std::to_string(frame)+".txt"));
            risk_file<<t10::risk.state<<' '<<t10::risk.reason<<' '
                     <<z.axis.x()<<' '<<z.axis.y()<<' '<<z.axis.z()<<' '
                     <<z.trigger<<' '<<z.admitted<<' '<<z.final_check<<'\\n';
          }'''),
])

patch("causal.cpp", [
    ("    auto states=file(out/", """    const bool prediction_timing=std::getenv("T4_VISUALIZE")!=nullptr;
    auto prediction_log=file(out/"t10_prediction_timing.csv",
      "frame,maximum_predict_wall_gap_ms,maximum_predict_sensor_gap_ms,imu_samples");
    Clock::time_point previous_predict_wall{};
    auto states=file(out/"""),
    ("    while(scans>>ns>>scan_file) {", """    while(scans>>ns>>scan_file) {
      double max_predict_wall_gap=0.,max_predict_sensor_gap=0.;"""),
    ("        { t8p::Phase phase(t8p::Predict); tracker.predict(t,acc,gyro); }",
     """        if(prediction_timing){
          const auto now=Clock::now();
          if(previous_predict_wall!=Clock::time_point{})
            max_predict_wall_gap=std::max(max_predict_wall_gap,
                 std::chrono::duration<double,std::milli>(now-previous_predict_wall).count());
          if(last_imu)max_predict_sensor_gap=std::max(max_predict_sensor_gap,double(imu_ns-last_imu)*1e-6);
          previous_predict_wall=now;
        }
        { t8p::Phase phase(t8p::Predict); tracker.predict(t,acc,gyro); }"""),
    ("      poses.flush(); actions.flush();", """      if(prediction_timing)
        prediction_log<<frame<<','<<max_predict_wall_gap<<','<<max_predict_sensor_gap<<','<<imu_n<<'\\n';
      poses.flush(); actions.flush();"""),
])
