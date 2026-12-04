"""Use the archived sensor loop and the original UKF with controlled injection hooks."""
from pathlib import Path
import sys

base,output=map(Path,sys.argv[1:])
p=output/"causal.cpp"
s=p.read_text()
def once(s,old,new):
    if s.count(old)!=1:raise RuntimeError(old)
    return s.replace(old,new)
header=(base/"hdl_localization/pose_estimator.hpp").read_text()
source=(base/"pose_estimator.cpp").read_text()
header=once(header,"  DecisionHook decision_hook;","""  DecisionHook decision_hook;
  Eigen::Vector3f research_guess_shift=Eigen::Vector3f::Zero();
  void research_translate_mean(const Eigen::Vector3f& offset);
""")
source=once(source,"  registration->align(*aligned, init_guess);","""  init_guess.block<3,1>(0,3)+=research_guess_shift;
  research_guess_shift.setZero();
  registration->align(*aligned, init_guess);""")
source=once(source,"Eigen::MatrixXf PoseEstimator::covariance() const {",
            """void PoseEstimator::research_translate_mean(const Eigen::Vector3f& offset) {
  if(odom_ukf)throw std::runtime_error("state experiment expects a single UKF");
  ukf->mean.head<3>()+=offset;
}

Eigen::MatrixXf PoseEstimator::covariance() const {""")
(output/"hdl_localization").mkdir(exist_ok=True)
(output/"hdl_localization/pose_estimator.hpp").write_text(header)
(output/"tracker.cpp").write_text(source)

s=once(s,'#include "bias_fine.hpp"','#include "recovery.hpp"')
s=once(s,'||mode.rfind("T4_",0)==0,"bad mode"','||mode.rfind("T4_",0)==0||mode.rfind("T5_",0)==0,"bad mode"')
s=once(s,'const bool t4_mode=mode.rfind("T4_",0)==0;',
       '''const bool t5_mode=mode.rfind("T5_",0)==0;
    const bool t4_mode=mode.rfind("T4_",0)==0;''')
s=once(s,'const bool t3_mode=mode.rfind("T3_",0)==0||t4_mode;',
       '''const char t5_arm=t5_mode?mode.back():'A';
    const bool t3_mode=mode.rfind("T3_",0)==0||t4_mode||(t5_mode&&t5_arm!='A');''')
s=once(s,'    auto t3_log=file(',r'''    const char* delta_setting=std::getenv("T5_DELTA");
    const double t5_delta=delta_setting?std::stod(delta_setting):0.;
    const char* type_setting=std::getenv("T5_INJECTION");
    const std::string type=type_setting?type_setting:"STATE";
    const char* warm_setting=std::getenv("T5_WARMUP");
    const int warm=warm_setting?std::stoi(warm_setting):0;
    std::unique_ptr<t5::SurfaceIndex> t5_surface;
    if(t5_mode&&(t5_arm=='E'||t5_arm=='F'))
      t5_surface.reset(new t5::SurfaceIndex(std::getenv("T3_FINE_TILE")));
    auto t5_log=file(out/"t5_events.csv","frame,stamp_ns,arm,trigger,accepted,switched,submitted_switch,status,final_check,weak_ratio,geometry_hits,coarse_points,slots,modes,sigma_m,radius_m,extended,outward,det_s,coarse_s,bank_s,geom_s,fine_s,guard_s,strong_m,rotation_deg,strong_cost,fine_retention,submitted_pose");
    auto t5_bank=file(out/"t5_bank.csv","frame,kind,index,u_m,native_cost,kkt,pose");
    auto t5_pairs=file(out/"t5_pairs.csv","frame,left,right,common,selected,blocks,physical_bins,positive_margin,loss_left,loss_right,without_best,max_share,decisive");
    auto t5_seed=file(out/"t5_injection.csv","frame,stamp_ns,kind,shift_m,mean_before,covariance_before");
    auto t3_log=file(''')
s=once(s,'      Pose pred=tracker.matrix(),base=pred;',r'''      if(t5_mode&&frame==warm){
        t5_seed<<frame<<','<<ns<<','<<type<<','<<t5_delta<<',';
        list(t5_seed,tracker.logged_mean());t5_seed<<',';list(t5_seed,tracker.covariance());t5_seed<<'\n';
        const Eigen::Vector3f offset(float(t5_delta),0,0);
        if(type=="STATE")tracker.research_translate_mean(offset);
        else if(type=="OPTIMIZER")tracker.research_guess_shift=offset;
        else throw std::runtime_error("unknown injection protocol");
      }
      Pose pred=tracker.matrix(),base=pred;''')
s=once(s,'        if(t4_mode){',r'''        if(t5_mode){
          if(frame<warm||t5_arm=='A'){
            t4_return=Clock::now();
            return true;
          }
          const double now=ns*1e-9;
          const double dt=t4_last_time>0.?now-t4_last_time:.10;
          if(t4_last_time>0.&&dt>0.)
            t4_speed=(initial.block<3,1>(0,3)-t4_previous.block<3,1>(0,3)).norm()/dt;
          t4_previous=initial;t4_last_time=now;
          t5::Result z;
          if(t5_arm=='G'){
            auto prior=t4::decide(*t3_native,*t3_map,raw,scan,base,initial,'F',t4_speed,dt);
            z.final=prior.final;z.admitted=prior.admitted;z.trigger=prior.trigger;z.ratio=prior.ratio;z.axis=prior.axis;
            z.det_s=prior.detect_s;z.bank.t0=prior.bank_s;z.coarse_s=prior.profile_s+prior.selection_s;
            z.fine_s=prior.fine_s;z.guard_s=prior.guard_s;z.geometry_hits=prior.hits;
            z.coarse_points=prior.retained;z.state="FROZEN_T4";z.switched=prior.switched;
          }else{
            const auto path=dir/(scan_file+".origins");
            std::vector<Eigen::Vector3f> origins;
            if(fs::is_regular_file(path)){
              std::ifstream values(path,std::ios::binary);
              origins.resize(raw->size());
              for(auto& p:origins)values.read(reinterpret_cast<char*>(p.data()),3*sizeof(float));
              need(bool(values)&&values.peek()==std::char_traits<char>::eof(),"beam origin sidecar differs from point cloud");
            }
            z=t5::decide(*t3_native,*t3_map,t5_surface.get(),raw,scan,base,initial,
                         cov_before.topLeftCorner<3,3>().cast<double>(),t5_arm,t4_speed,dt,
                         origins.empty()?nullptr:&origins);
          }
          trigger=z.trigger?"PHYSICAL_SCHUR_TRANSLATION":"NONE";
          if(z.admitted&&z.final.allFinite()){
            update=z.final;actual=proposal="T5_"+z.state;
          }
          t5_log<<frame<<','<<ns<<','<<t5_arm<<','<<z.trigger<<','<<z.admitted<<','<<z.switched<<','<<(z.admitted&&z.switched)<<','
                <<z.state<<','<<z.final_check<<','<<z.ratio<<','<<z.geometry_hits<<','<<z.coarse_points<<','<<z.bank.slots.size()<<','<<z.modes.size()<<','
                <<z.bank.sigma<<','<<z.bank.radius<<','<<z.bank.extended<<','<<z.bank.outward<<','<<z.det_s<<','<<z.coarse_s<<','<<z.bank.t0<<','
                <<z.geom_s<<','<<z.fine_s<<','<<z.guard_s<<','<<z.strong_m<<','<<z.rotation_deg<<','<<z.strong_cost<<','<<z.fit.retention<<',';
          list(t5_log,update);t5_log<<'\n';
          for(const auto& q:z.pairs){
            const auto& c=std::get<2>(q);
            t5_pairs<<frame<<','<<std::get<0>(q)<<','<<std::get<1>(q)<<','<<c.common<<','<<c.count<<','<<c.blocks<<','<<c.physical<<','
                    <<c.positive<<','<<c.ea<<','<<c.eb<<','<<c.without_best<<','<<c.max_share<<','<<c.better()<<'\n';
          }
          auto archive=[&](const auto& data,const char* kind){
            for(std::size_t i=0;i<data.size();++i){
              const auto& q=data[i];
              t5_bank<<frame<<','<<kind<<','<<i<<','<<q.u<<','<<q.cost<<','<<q.kkt<<',';
              list(t5_bank,t3_native->transform(q.x));t5_bank<<'\n';
            }
          };
          archive(z.bank.slots,"SLOT");archive(z.modes,"MODE");
          if(z.trigger&&std::getenv("T4_VISUALIZE")){
            const auto dir=out/("r2_"+std::to_string(frame));
            fs::create_directories(dir);
            std::ofstream slots(dir/"slots.tsv");
            const auto& c=z.modes;
            for(std::size_t i=0;i<c.size();++i){
              const auto P=t3_native->transform(c[i].x);
              slots<<i<<' '<<c[i].u<<' '<<-c[i].cost<<' '<<c[i].kkt;
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<P(a,b);
              slots<<'\n';
            }
            if(c.empty()){
              slots<<"0 0 0 0";
              for(int a=0;a<4;++a)for(int b=0;b<4;++b)slots<<' '<<update(a,b);
              slots<<'\n';
            }
            std::ofstream axis(dir/"axis.tsv"),pred_map(dir/"pred.tsv");
            axis<<(base.block<3,3>(0,0).transpose().cast<double>()*z.axis).transpose()<<" 0 0 0\n";
            pred_map<<base<<'\n';
          }
          decision_s=elapsed(begun);
          t4_return=Clock::now();
          return true;
        }
        if(t4_mode){''')
p.write_text(s)
