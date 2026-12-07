#include "bias_fine.hpp"
#include <iostream>
#include <string>

using namespace t3;

int main(int argc, char** argv) {
  if (argc != 5) return 2;
  auto target = Cloud::Ptr(new Cloud);
  if (pcl::io::loadPCDFile(argv[1], *target)<0) return 3;
  Native solver(target);
  FineMap fine(argv[2]);
  std::ifstream input(argv[3]);
  std::ofstream output(argv[4]);
  if (!input || !output) return 4;
  output << std::setprecision(17);
  output << "frame,axis,u_m,profile,source_points,ndt_cost,pointplane_cost,pointplane_valid,frozen_association_cost,pose\n";
  std::ofstream axes(std::string(argv[4])+".axes");
  axes << std::setprecision(17);
  axes << "frame,scan_points,fine_hits,fine_eigen,fine_axis,native_eigen,native_axis,normal_second_moment,fine_hessian,native_hessian\n";
  int frame;
  std::string path;
  while (input >> frame >> path) {
    Pose base;
    for(int i=0;i<4;++i) for(int j=0;j<4;++j) input >> base(i,j);
    Eigen::Vector3d physical_axis;
    for(int i=0;i<3;++i) input >> physical_axis(i);
    auto raw=Cloud::Ptr(new Cloud);
    if(pcl::io::loadPCDFile(path,*raw)<0) return 5;
    auto all=voxel(raw,.10), small=voxel(raw,.20);
    const auto hits=fine.pairs(*small,base);
    const auto stats=geometry(*small,base,hits);
    const V6 x=chart(base);
    solver.setInputSource(all);
    const auto eval=solver.evaluate(x);
    V6 scale; scale << 1,1,1,.2,.2,.2;
    const auto ns=t10::spectrum((scale.asDiagonal()*eval.h*scale.asDiagonal()).eval());
    M6 H=M6::Zero();
    for(const auto& h:hits){
      V6 J;
      J.head<3>()=h.n;
      J.tail<3>()=(base.block<3,3>(0,0)*small->at(h.id).getVector3fMap()).cast<double>().cross(h.n)/5.;
      H.noalias()+=J*J.transpose();
    }
    axes<<frame<<','<<small->size()<<','<<hits.size()<<',';
    t13::write(axes,stats.eigen);axes<<',';t13::write(axes,stats.axis);axes<<',';
    t13::write(axes,ns.eigen);axes<<',';t13::write(axes,ns.axis);axes<<',';
    t13::write(axes,H.topLeftCorner<3,3>());axes<<',';
    t13::write(axes,H);axes<<',';t13::write(axes,eval.h);axes<<'\n';
    if(frame==181||frame==192||frame==200)continue;
    const std::vector<std::pair<std::string,Eigen::Vector3d>> dirs{
        {"NATIVE",ns.axis},{"FINE",stats.axis},{"PHYSICAL",physical_axis.normalized()}};
    for(const auto& [name,axis]:dirs){
      if((name=="NATIVE"&&!ns.valid)||(name=="FINE"&&hits.size()<250)) continue;
      const V6 w=weak(axis);
      const L5 S=strong(axis);
      auto selected=t4::coarse_pool(all,solver,x,S,w,'S',45101);
      solver.setInputSource(selected);
      const auto reusable=solver.profile(x,S);
      const int cells=(name=="PHYSICAL"&&(frame==221||frame==244))?22:11;
      const auto emit=[&](double u,const std::string& method,const V6& pose){
        const Pose T=solver.transform(pose);
        const auto associated=fine.pairs(*small,T);
        const double loss=cost(*small,solver,pose,associated);
        output<<frame<<','<<name<<','<<u<<','<<method<<','<<selected->size()<<','
              <<solver.scalar(pose)<<','<<loss<<','<<associated.size()<<','<<cost(*small,solver,pose,hits)<<',';
        t13::write(output,T);output<<'\n';
      };
      for(int k=-cells;k<=cells;++k){
        const double u=.2*k;
        const V6 seed=x+w*u;
        const auto fit=solver.profile(seed,S);
        emit(u,"DIRECT7_FIXED",seed);
        emit(u,"E0_SHARED",seed+S*reusable.delta);
        emit(u,"D0_PROFILE",seed+S*fit.delta);
      }
    }
    axes.flush();
    output.flush();
  }
}
