"""Apply the isolated T9 changes to the generated T8 snapshot."""
from pathlib import Path
import sys

build = Path(sys.argv[1])
repo = Path(__file__).resolve().parent


def patch(path, edits):
    target = build / path
    text = target.read_text()
    for original, replacement in edits:
        if text.count(original) != 1:
            raise ValueError(f"{path}: expected exactly one occurrence of {original!r}")
        text = text.replace(original, replacement)
    target.write_text(text)


patch("pclomp/ndt_omp_impl.hpp", [
    ("computePointDerivatives(x, point_gradient_, point_hessian_);}",
     "computePointDerivatives(x, point_gradient_, point_hessian_, "
     "t9::skip_unused_hessian() ? compute_hessian : true);}"),
])
patch("strong_ndt.hpp", [
    (" Evaluation evaluate(", (repo / "native_overlay.inc").read_text() + " Evaluation evaluate("),
    ("{t8p::Tick xform(t8p::Transform);pcl::transformPointCloud(*input_,moved_,transform(x));}",
     "update_moved(x);"),
    ("const auto eval=evaluate(center+P*v,false);", "const double cost=score_only(center+P*v);"),
    ("if(eval.cost<r.e.cost-1e-10)", "if(cost<r.e.cost-1e-10)"),
    (" Cloud moved_;", " Cloud moved_;\n V6 moved_chart_=V6::Zero();\n bool moved_valid_=false;"),
])
patch("recovery.hpp", [
    ("inline std::vector<Candidate> peaks(", (repo / "profile_overlay.inc").read_text() +
     "inline std::vector<Candidate> peaks("),
    ("z.bank=search(solver,x,S,w,radius,sigma,3);",
     "z.bank=t9::reuse_bank()?reuse(solver,x,S,w,radius,sigma):search(solver,x,S,w,radius,sigma,3);"
     " if(t9::audit())audit_scores(solver,x,S,w,z.bank);"),
    ("solver.evaluate(proposal,false).cost", "solver.score_only(proposal)"),
])

patch("strong_ndt.hpp", [
    (" double scalar(", (repo / "bound_overlay.inc").read_text() + " double scalar("),
    ("if(t9::scalar_trials() && moved_valid_", "if(t9::cache() && moved_valid_"),
])
patch("recovery.hpp", [
    ("inline std::vector<Candidate> peaks(", (repo / "bound_probe.inc").read_text() +
     "inline std::vector<Candidate> peaks("),
    ("if(t9::audit())audit_scores(solver,x,S,w,z.bank);",
     "if(t9::audit())audit_scores(solver,x,S,w,z.bank);"
     " if(t9::bounds())bound_probe(solver,pool,x,S,w,z.bank);"),
    ("Result z;z.final=z.coarse=base;", "Result z;z.final=z.coarse=base;fine.clear_cache();"),
    ("V6 center=x+S*fit.delta;", """V6 center=x+S*fit.delta;
 if(t9::variant=="C"){
   static Native coarse(solver.target_cloud(),2.f);
   coarse.setInputSource(pool);
   const auto start_coarse=coarse.profile(x,S);
   const auto refined=solver.profile(x,S,start_coarse.delta);
   center=x+S*refined.delta;
 }"""),
])
patch("fine_online.hpp", [
    (" public:\n explicit FineMap", """ const Cloud* last_scan_=nullptr;
 Pose last_pose_=Pose::Identity();
 std::vector<Hit> last_hits_;
 public:
 void clear_cache(){last_scan_=nullptr;last_hits_.clear();}
 explicit FineMap"""),
    ("   std::vector<Hit> hits;\n   std::vector<int> near(1);",
     """   if(t9::cache() && last_scan_==&scan && (last_pose_.array()==t.array()).all())return last_hits_;
   std::vector<Hit> hits;
   std::vector<int> near(1);"""),
    ("   return hits;\n }\n};", """   if(t9::cache()){last_scan_=&scan;last_pose_=t;last_hits_=hits;}
   return hits;
 }
};""")
])
patch("recovery.hpp", [
    ("inline Result decide(", "inline Result decide_once("),
    ("const std::vector<Eigen::Vector3f>* origins=nullptr){",
     "const std::vector<Eigen::Vector3f>* origins,bool frozen){"),
    ("z.bank=t9::reuse_bank()?reuse", "z.bank=!frozen&&t9::reuse_bank()?reuse"),
    (" if(z.admitted)z.final=solver.transform(proposal);\n return z;\n}\n}",
     """ if(z.admitted)z.final=solver.transform(proposal);
 return z;
}
inline Result decide(Native& solver,FineMap& fine,SurfaceIndex* surface,const Cloud::Ptr& raw,
 const Cloud::Ptr& all,const Pose& base,const Pose& pred,const Eigen::Matrix3d& cov,char arm,double speed,
 double dt,const std::vector<Eigen::Vector3f>* origins=nullptr){
 auto result=decide_once(solver,fine,surface,raw,all,base,pred,cov,arm,speed,dt,origins,false);
 if(t9::variant!="E3"||std::getenv("T9_E3_DISABLE_FALLBACK")||!result.trigger||result.admitted)return result;
 auto fallback=decide_once(solver,fine,surface,raw,all,base,pred,cov,arm,speed,dt,origins,true);
 std::cerr<<"T9_FALLBACK,"<<result.final_check<<','<<fallback.final_check<<'\\n';
 fallback.det_s+=result.det_s;fallback.coarse_s+=result.coarse_s;fallback.bank.t0+=result.bank.t0;
 fallback.fine_s+=result.fine_s;fallback.guard_s+=result.guard_s;fallback.geom_s+=result.geom_s;
 return fallback;
}
}"""),
])
patch("recovery.hpp", [
    ("Result z;z.final=z.coarse=base;fine.clear_cache();", """Result z;z.final=z.coarse=base;fine.clear_cache();
 if(t9::variant=="C6"){
   const auto start=Time::now();
   t8p::Phase phase(t8p::Coarse);
   static Native coarse(solver.target_cloud(),2.f);
   coarse.setMaximumIterations(25);solver.setMaximumIterations(25);
   coarse.setInputSource(all);solver.setInputSource(all);
   Cloud destination;
   coarse.align(destination,pred);
   const Pose initial=coarse.getFinalTransformation();
   solver.align(destination,initial);
   z.coarse=initial;z.final=solver.getFinalTransformation();z.trigger=true;
   z.admitted=coarse.hasConverged()&&solver.hasConverged()&&z.final.allFinite();
   z.state=z.admitted?"NDT_COARSE_FINE":"NDT_COARSE_FINE_REJECTED";
   z.coarse_s=seconds(start);return z;
 }"""),
])
patch("causal.cpp", [
    ('            std::ofstream slots(dir/"slots.tsv");\n            const auto& c=z.modes;',
     '''            std::ofstream event(dir/"t9_recovery.txt");
            event<<z.state<<' '<<z.final_check<<' '<<(z.admitted&&z.switched)<<'\\n';
            std::ofstream slots(dir/"slots.tsv");
            const auto& c=z.modes;'''),
])
