#pragma once

namespace r2 {

struct ProbeValue {
  double reward=0.;
  double gradient=0.;
};

class Matcher : public m1::Matcher {
public:
  using m1::Matcher::Matcher;

  std::vector<ProbeValue> probe(const Cloud& scan,const Pose& seed,const m1::Vector& axis,double radius) const {
    const Eigen::Vector3f angular=(axis.tail<3>()/5.).cast<float>();
    const Eigen::Vector3f velocity=seed.topLeftCorner<3,3>()*axis.head<3>().cast<float>();
    const Eigen::Vector3f rot_axis=angular.norm()>0.f?Eigen::Vector3f(angular.normalized()):Eigen::Vector3f(Eigen::Vector3f::UnitX());
    const Eigen::AngleAxisf rotation(float(radius)*angular.norm(),
                                     rot_axis);
    Pose trial=seed;
    trial.topLeftCorner<3,3>()=seed.topLeftCorner<3,3>()*rotation.toRotationMatrix();
    trial.topRightCorner<3,1>()+=float(radius)*velocity;
    Cloud moved;
    pcl::transformPointCloud(scan,moved,trial);
    std::vector<TargetGridLeafConstPtr> leaves;
    leaves.reserve(7);
    std::vector<ProbeValue> values(scan.size());
    for(std::size_t i=0;i<scan.size();++i) {
      target_cells_.getNeighborhoodAtPoint7(moved[i],leaves);
      if(leaves.empty()) continue;
      const auto x=moved[i].getVector3fMap().cast<double>().eval();
      const auto tangent=(velocity+trial.topLeftCorner<3,3>()*angular.cross(scan[i].getVector3fMap())).eval();
      auto& value=values[i];
      for(const auto* leaf:leaves) {
        const Eigen::Vector3f offset=(x-leaf->getMean()).cast<float>();
        const Eigen::Vector3f q=leaf->getInverseCov().cast<float>()*offset;
        const float b=gauss_d2_;
        const float exponent=std::exp(-.5f*b*offset.dot(q));
        const float gate=b*exponent;
        if(!(gate>=0.f&&gate<=1.f)) continue;
        value.reward+=-gauss_d1_*exponent;
        value.gradient+=-gauss_d1_*gate*tangent.dot(q);
      }
    }
    return values;
  }
};

struct Selection {
  m1::Selection scan;
  double budget=1., radius=0., risk_m=0., secant_curvature=0., score_gap=0., error_difference=0.;
  bool reallocation=false;
  std::string status="UNAVAILABLE";
};
using Feature=Eigen::Matrix<double,15,1>;

inline std::vector<int> groupRepresentatives(const std::vector<int>& ids,const std::vector<Feature>& features,
                                             std::size_t count) {
  const auto n=ids.size();
  std::vector<int> kept;
  kept.reserve(count);
  Feature discrepancy=Feature::Zero();
  for(std::size_t i=0;i<count;++i) {
    const auto begin=i*n/count,end=(i+1)*n/count;
    Feature sum=Feature::Zero();
    for(auto j=begin;j<end;++j) sum+=features[ids[j]];
    const Feature local=sum/double(end-begin);
    const Feature target=sum*(double(count)/n);
    auto error=[&](int index) {
      return (discrepancy+features[index]-target).squaredNorm()+(features[index]-local).squaredNorm();
    };
    int best=ids[begin];
    double minimum=error(best);
    for(auto j=begin+1;j<end;++j) {
      const double candidate=error(ids[j]);
      if(candidate<minimum){best=ids[j];minimum=candidate;}
    }
    discrepancy+=features[best]-target;
    kept.push_back(best);
  }
  return kept;
}

inline Selection select(const Matcher& map,const Cloud::ConstPtr& source,const Pose& prediction,bool adaptive) {
  const auto started=Clock::now();
  Selection result;
  auto& scan=result.scan;
  scan.original=source;
  scan.selected=source;
  auto finish=[&](){
    scan.selection_ms=1000*elapsed(started);
    return std::move(result);
  };
  const auto n=source->size();
  if(n<2 || !prediction.allFinite()){scan.fallback=true;return finish();}
  const auto q0=Clock::now();
  const auto center=map.moments(*source,prediction);
  scan.queries=n;
  scan.query_ms=1000*elapsed(q0);
  for(const auto& p:center) {
    scan.full+=p.information;
    scan.full_gradient+=p.gradient;
    scan.full_reward+=p.reward;
  }
  const m1::Matrix mean=scan.full/double(n);
  Eigen::SelfAdjointEigenSolver<m1::Matrix> eig(mean);
  if(eig.info()!=Eigen::Success || eig.eigenvalues().maxCoeff()<1e-14){scan.fallback=true;return finish();}
  const auto values=eig.eigenvalues();
  const double edge=values.maxCoeff()*1e-6;
  const m1::Vector val=values.cwiseMax(edge);
  const m1::Matrix whiten=eig.eigenvectors()*val.cwiseSqrt().cwiseInverse().asDiagonal();
  const m1::Vector gradient=scan.full_gradient/double(n);
  m1::Vector step=-eig.eigenvectors()*val.cwiseInverse().asDiagonal()*eig.eigenvectors().transpose()*gradient;
  const double length=step.norm();
  if(length>1e-8) step/=length;
  else step=eig.eigenvectors().col(0);
  const double radius=std::clamp(length,.05,.20);
  result.radius=radius;
  const auto q1=Clock::now();
  const auto probe=map.probe(*source,prediction,step,radius);
  scan.queries+=n;
  scan.query_ms+=1000*elapsed(q1);
  double full_change=0.,full_end_gradient=0.;
  for(std::size_t i=0;i<n;++i) {
    full_change+=probe[i].reward-center[i].reward;
    full_end_gradient+=probe[i].gradient;
  }
  full_change/=n;
  full_end_gradient/=n;
  const double full_seed_gradient=step.dot(gradient);
  const double projected=std::max(edge,step.dot(mean*step));
  const double scale=std::sqrt(projected);
  result.score_gap=full_change;
  result.secant_curvature=(full_end_gradient-full_seed_gradient)/radius;
  std::vector<Feature> feature(n);
  std::vector<m1::Cell> bins(n);
  std::vector<int> ids(n);
  std::iota(ids.begin(),ids.end(),0);
  const double reward_scale=std::max(scan.full_reward/n,1e-6);
  for(std::size_t i=0;i<n;++i) {
    const auto& p=center[i];
    feature[i].head<6>().noalias()=whiten.transpose()*p.gradient;
    feature[i].segment<6>(6)=(whiten.transpose()*p.information*whiten).diagonal();
    feature[i][12]=p.reward/reward_scale;
    feature[i][13]=(probe[i].reward-p.reward)/(radius*scale);
    feature[i][14]=(probe[i].gradient-step.dot(p.gradient))/scale;
    bins[i]=m1::cell((*source)[i],.8);
  }
  std::sort(ids.begin(),ids.end(),[&](int a,int b){return bins[a]!=bins[b]?bins[a]<bins[b]:a<b;});
  for(const double budget:{.5,.8}) {
    if(budget>.5&&!adaptive) break;
    const auto count=std::max<std::size_t>(1,std::floor(n*budget));
    auto chosen=groupRepresentatives(ids,feature,count);
    scan.subset.setZero();
    scan.subset_gradient.setZero();
    scan.subset_reward=0.;
    double change=0., end_gradient=0.;
    for(int idx:chosen) {
      const auto& p=center[idx];
      scan.subset+=p.information;
      scan.subset_gradient+=p.gradient;
      scan.subset_reward+=p.reward;
      change+=probe[idx].reward-p.reward;
      end_gradient+=probe[idx].gradient;
    }
    change/=count;
    end_gradient/=count;
    const double start_error=step.dot(scan.subset_gradient/double(count))-full_seed_gradient;
    const double end_error=end_gradient-full_end_gradient;
    result.error_difference=change-full_change;
    m1::Matrix normalized=whiten.transpose()*scan.subset*whiten/double(count);
    for(int i=0;i<6;++i) if(values[i]<edge) {
      normalized.row(i).setZero();
      normalized.col(i).setZero();
      normalized(i,i)=1.;
    }
    scan.worst=Eigen::SelfAdjointEigenSolver<m1::Matrix>(normalized,Eigen::EigenvaluesOnly).eigenvalues()[0];
    scan.weak=values[0]>edge?normalized(0,0)*double(count)/n:0.;
    // Secant is a sensitivity proxy on the sampled chord, not a curvature bound.
    const double curvature=std::max(result.secant_curvature,.02*projected);
    const double derivative_error=std::max({std::abs(start_error),std::abs(end_error),
                                            std::abs(result.error_difference)/radius});
    result.risk_m=derivative_error/curvature;
    const bool near_flip=full_change*change<0. &&
                         std::abs(result.error_difference)>radius*.01*curvature;
    const bool faithful=result.risk_m<=.01&&!near_flip;
    if(scan.worst<.75 || (adaptive&&!faithful)) {
      result.reallocation=true;
      continue;
    }
    result.budget=budget;
    result.status=faithful?"PASS_SAMPLED":"FIXED_BUDGET_RISK";
    std::sort(chosen.begin(),chosen.end());
    scan.retained=std::move(chosen);
    auto out=Cloud::Ptr(new Cloud);
    out->reserve(count);
    out->header=source->header;
    out->sensor_origin_=source->sensor_origin_;
    out->sensor_orientation_=source->sensor_orientation_;
    std::size_t j=0;
    for(std::size_t i=0;i<n;++i) {
      if(j<scan.retained.size()&&scan.retained[j]==int(i)) {
        out->push_back((*source)[i]);
        ++j;
      } else scan.removed.push_back(i);
    }
    scan.selected=out;
    return finish();
  }
  scan.fallback=true;
  result.status="FULL_FALLBACK";
  return finish();
}

} // namespace r2
