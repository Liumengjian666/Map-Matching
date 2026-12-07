#pragma once

namespace m1 {
inline int fixedExperiment(const fs::path& frames,const fs::path& output) {
  fs::create_directories(output);
  std::ifstream fixture(frames);
  std::ofstream stats(output/"fixed.csv"), curve(output/"curves.csv"), points(output/"points.csv");
  stats<<std::setprecision(12)<<"frame,method,fraction,seed,n,k,worst,weak,angle_deg,step_error,selection_ms,ndt_ms,converged,iterations,end,full_inorm,subset_inorm,eig_full,eig_subset,hessian_euler,gradient_euler,score_error\n";
  curve<<std::setprecision(12)<<"frame,method,fraction,seed,offset_m,reward\n";
  points<<std::setprecision(8)<<"frame,method,fraction,seed,id,x,y,z,weak_energy,discriminative_proxy,retained\n";
  std::string name,map_path,scan_path,active_map;
  std::unique_ptr<Matcher> solver;
  while(fixture>>name>>map_path>>scan_path) {
    Pose center=readPose(fixture);
    Eigen::Vector3f axis;
    need(bool(fixture>>axis.x()>>axis.y()>>axis.z()),"missing profile axis");
    axis.normalize();
    if(active_map!=map_path){ solver=std::make_unique<Matcher>(load(map_path)); active_map=map_path; }
    auto& matching=*solver;
    auto source=downsample(load(scan_path));
    const auto raw_moments=matching.moments(*source,center);
    Pose low=center, high=center;
    low.topRightCorner<3,1>()-=1.2f*axis;
    high.topRightCorner<3,1>()+=1.2f*axis;
    const auto early=matching.moments(*source,low), late=matching.moments(*source,high);
    Eigen::Matrix<double,6,1> axis_body=Vector::Zero();
    axis_body.head<3>()=(center.topLeftCorner<3,3>().transpose()*axis).cast<double>();
    for(auto method:{"FULL","RANDOM","VOXEL","STABLE","M1"}) {
      for(double fraction:{.2,.5,.8,1.}) {
        if((std::string(method)=="FULL") != (fraction==1.)) continue;
        for(unsigned seed:{7,19,41}) {
          if(seed!=7 && std::string(method)!="RANDOM") continue;
          Selection selected=select(matching,source,center,method,fraction,seed,false);
          const auto n=source->size(), k=selected.selected->size();
          auto solve=[](const Matrix& h,const Vector& g) {
            const Matrix damped=h+Matrix::Identity()*std::max(1.e-9,h.trace()*1.e-6);
            Vector step=-damped.ldlt().solve(g);
            return step;
          };
          const double dot=selected.full_gradient.dot(selected.subset_gradient);
          const double norm=selected.full_gradient.norm()*selected.subset_gradient.norm();
          const double angle=norm>1.e-15 ? std::acos(std::clamp(dot/norm,-1.,1.))*deg : 0.;
          const double step=(solve(selected.full,selected.full_gradient)-solve(selected.subset,selected.subset_gradient)).norm();
          Vector g; Matrix h;
          const double native=matching.nativeDerivatives(selected.selected,center,g,h)/k;
          Eigen::SelfAdjointEigenSolver<Matrix> ef(selected.full/double(n)), es(selected.subset/double(k));
          const auto started=Clock::now();
          matching.setInputSource(selected.selected);
          Cloud moved;
          matching.align(moved,center);
          const auto ms=elapsed(started)*1000;
          stats<<name<<','<<method<<','<<fraction<<','<<seed<<','<<n<<','<<k<<','<<selected.worst<<','<<selected.weak
               <<','<<angle<<','<<step<<','<<selected.selection_ms<<','<<ms<<','<<matching.hasConverged()<<','<<matching.getFinalNumIteration()<<',';
          list(stats,matching.getFinalTransformation());stats<<',';
          list(stats,selected.full/double(n));stats<<',';
          list(stats,selected.subset/double(k));stats<<',';
          list(stats,ef.eigenvalues());stats<<',';
          list(stats,es.eigenvalues());stats<<',';
          list(stats,h/double(k));stats<<',';
          list(stats,g/double(k));stats<<','<<std::abs(native-selected.subset_reward/k)<<'\n';
          stats.flush();
          for(int slot=-11;slot<=11;++slot) {
            Pose trial=center;
            trial.topRightCorner<3,1>()+=float(slot)*.2f*axis;
            const double value=matching.fixed(*selected.selected,trial).native/k;
            curve<<name<<','<<method<<','<<fraction<<','<<seed<<','<<slot*.2<<','<<value<<'\n';
          }
          if(fraction==.5 || fraction==1.) {
            for(std::size_t i=0;i<n;++i){
              const bool keep=std::binary_search(selected.retained.begin(),selected.retained.end(),int(i));
              const auto p=(*source)[i];
              const double energy=axis_body.dot(raw_moments[i].information*axis_body);
              points<<name<<','<<method<<','<<fraction<<','<<seed<<','<<i<<','<<p.x<<','<<p.y<<','<<p.z
                    <<','<<energy<<','<<std::abs(early[i].reward-late[i].reward)<<','<<keep<<'\n';
            }
          }
        }
      }
    }
  }
  need(fixture.eof()&&!active_map.empty(),"invalid fixed fixture");
  return 0;
}
}
