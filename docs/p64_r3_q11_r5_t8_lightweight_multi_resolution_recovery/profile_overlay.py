"""Build a timing-only overlay of the accepted T7 A/D executable."""
import hashlib
from pathlib import Path
import shutil
import sys

old,ndt,out=map(Path,sys.argv[1:])
docs=old/"docs"
source=old/"run/t7_adaptive/bin"
out.mkdir(parents=True,exist_ok=True)
for folder in ("hdl_localization","kkl"):
    shutil.copytree(source/folder,out/folder,dirs_exist_ok=True)
(out/"pclomp").mkdir(exist_ok=True)
for name in ("ndt_omp.h","voxel_grid_covariance_omp.h"):
    shutil.copyfile(ndt/"pclomp"/name,out/"pclomp"/name)
inputs=[]

def edit(src,dst,modifications):
    inputs.append(f"{hashlib.sha256(src.read_bytes()).hexdigest()}  {src}")
    text=src.read_text()
    for a,b in modifications:
        assert text.count(a)==1,(src,a[:90],text.count(a))
        text=text.replace(a,b)
    dst.write_text(text)

def copy_header(stage,name,changes):
    edit(next(docs.glob(f"*{stage}*/{name}")),out/name,changes)

def phase(line,name):
    return line,"{ t8p::Phase phase(t8p::"+name+"); "+line+" }"

edit(source/"causal.cpp",out/"causal.cpp",[
    ('    auto t5_seed=file(', '    auto t8_log=file(out/"t8_profile.csv","frame,stage,metric,value,unit");\n    auto t5_seed=file('),
    ('      const auto total_begin=Clock::now();','      t8p::totals={};\n      const auto total_begin=Clock::now();'),
    phase('tracker.predict(t,acc,gyro);','Predict'),
    phase('base_score=ndt->fixed(*scan,base,&native_points);\n        ndt->oracle(scan,base,1,&native_h);','Diagnostics'),
    ('      ++frame;\n    }','      t8p::dump(t8_log,frame);\n      ++frame;\n    }')])
edit(source/"tracker.cpp",out/"tracker.cpp",[
    phase('registration->align(*aligned, init_guess);','Native'),
    ('  const Eigen::MatrixXf noise=ukf->getMeasurementNoiseCov();',
     '  t8p::Phase phase(t8p::UKF);\n  const Eigen::MatrixXf noise=ukf->getMeasurementNoiseCov();')])
copy_header("t5","range_geometry.hpp",[])
copy_header("t5","recovery.hpp",[
    (' auto small=voxel(raw,.20);\n const auto stats=geometry(*small,base,fine.pairs(*small,base));',
     ' const auto stats=[&](){t8p::Phase phase(t8p::Detection);auto small=voxel(raw,.20);return geometry(*small,base,fine.pairs(*small,base));}();'),
    (' auto source=t4::fine_source(*raw);',
     ' auto source=[&](){t8p::Phase phase(t8p::Prepare);return t4::fine_source(*raw);}();'),
    (" const auto pool=t4::coarse_pool(all,solver,x,S,w,'S',45101);",
     " const auto pool=[&](){t8p::Phase phase(t8p::Prepare);return t4::coarse_pool(all,solver,x,S,w,'S',45101);}();"),
    (' const auto fit=solver.profile(x,S);',' const auto fit=[&](){t8p::Phase phase(t8p::Coarse);return solver.profile(x,S);}();'),
    phase('z.bank=search(solver,x,S,w,radius,sigma,3);','Bank'),
    phase('z.modes=peaks(solver,x,S,w,z.bank);','Modes'),
    ("   if(arm=='D'){\n     const auto best=","   if(arm=='D'){\n     t8p::Phase phase(t8p::Rank);\n     const auto best="),
    phase('z.fit=t4::refine(fine,solver,*source,center,z.axis,2);','Fine'),
    (' start=Time::now();\n solver.setInputSource(all);',
     ' start=Time::now();\n t8p::Phase phase(t8p::Guard);\n solver.setInputSource(all);')])
copy_header("t3","strong_ndt.hpp",[
    (' Evaluation evaluate(V6 x,bool hessian=true){',' Evaluation evaluate(V6 x,bool hessian=true){\n   t8p::Tick timer(t8p::Eval);'),
    ('pcl::transformPointCloud(*input_,moved_,transform(x));',
     '{t8p::Tick xform(t8p::Transform);pcl::transformPointCloud(*input_,moved_,transform(x));}'),
    ('   const double radius=.12;','   t8p::add(t8p::Profiles);\n   const double radius=.12;'),
    ('     const M5 H=P.transpose()*r.e.h*P;','     t8p::add(t8p::Iterations);t8p::Tick algebra(t8p::Algebra);\n     const M5 H=P.transpose()*r.e.h*P;'),
    ('     bool accepted=false;','     algebra.close();\n     bool accepted=false;'),
    ('++r.calls;++r.steps;accepted=true;','++r.calls;++r.steps;t8p::add(t8p::Steps);accepted=true;')])
copy_header("t3","fine_online.hpp",[
    ('   std::vector<Hit> hits;','   t8p::add(t8p::FineBatches);\n   std::vector<Hit> hits;'),
    ('     if(tree_.nearestKSearch(q,1,near,distance)!=1||distance[0]>.17*.17)continue;',
     '     t8p::add(t8p::FineQueries);\n     int found;\n     {t8p::Tick timer(t8p::Query,t8p::detail(t8p::Query),t8p::sample_period);found=tree_.nearestKSearch(q,1,near,distance);}\n'
     '     if(found!=1||distance[0]>.17*.17)continue;\n     t8p::Tick pairs(t8p::Pairs,t8p::detail(t8p::Pairs),t8p::sample_period);'),
    (' M6 H=M6::Zero();\n for(const auto& h:hits){',' t8p::Tick matrix(t8p::Covariance);\n M6 H=M6::Zero();\n for(const auto& h:hits){')])
copy_header("t4","bias_fine.hpp",[
    ('inline double exact(const std::vector<Sample>& data,double lo,double hi){',
     'inline double exact(const std::vector<Sample>& data,double lo,double hi){\n t8p::Tick timer(t8p::FineCost);'),
    ('inline std::vector<std::size_t> modes(const std::vector<Candidate>& grid){',
     'inline std::vector<std::size_t> modes(const std::vector<Candidate>& grid){\n t8p::Tick timer(t8p::FineCost);')])

path=ndt/"pclomp/ndt_omp_impl.hpp"
s=path.read_text()
a=s.index("::computeDerivatives(")
b=s.index("::computeAngleDerivatives",a)
part=s[a:b].replace("score_gradient.setZero();","t8p::add(compute_hessian?t8p::EvalH:t8p::EvalJ);\n\tscore_gradient.setZero();",1)
part=part.replace("switch (search_method) {","t8p::add(t8p::Queries);t8p::Tick query(t8p::Query,t8p::detail(t8p::Query),t8p::sample_period);\n\t\tswitch (search_method) {",1)
part=part.replace("double score_pt = 0;","query.close();t8p::add(t8p::Leaves,neighborhood.size());\n\t\tdouble score_pt = 0;",1)
part=part.replace("cell = *neighborhood_it;","t8p::Tick pairs(t8p::Pairs,t8p::detail(t8p::Pairs),t8p::sample_period);\n\t\t\tcell = *neighborhood_it;",1)
part=part.replace("computePointDerivatives(x, point_gradient_, point_hessian_);",
                  "pairs.close();{t8p::Tick timer(t8p::Jac,t8p::detail(t8p::Jac),t8p::sample_period);computePointDerivatives(x, point_gradient_, point_hessian_);}",1)
s=s[:a]+part+s[b:]
a=s.index("::updateDerivatives("); b=s.index("::computeHessian",a)
part=s[a:b].replace("Eigen::Matrix<float, 1, 4> x_trans4(","t8p::Tick score(t8p::Score,t8p::detail(t8p::Score),t8p::sample_period);\n\tEigen::Matrix<float, 1, 4> x_trans4(",1)
part=part.replace("Eigen::Matrix<float, 4, 6> c_inv4_x_point_gradient4","score.close();t8p::Tick grad(t8p::Grad,t8p::detail(t8p::Grad),t8p::sample_period);\n\tEigen::Matrix<float, 4, 6> c_inv4_x_point_gradient4",1)
part=part.replace("if (compute_hessian) {","grad.close();\n\tif (compute_hessian) {\n\t\tt8p::Tick h(t8p::Hess,t8p::detail(t8p::Hess),t8p::sample_period);",1)
(out/"pclomp/ndt_omp_impl.hpp").write_text(s[:a]+part+s[b:])
inputs.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}")
(out/"input_sources.sha256").write_text("\n".join(inputs)+"\n")
