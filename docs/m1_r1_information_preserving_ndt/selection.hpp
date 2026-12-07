#pragma once
#include <random>

namespace m1 {
using Matrix = Eigen::Matrix<double,6,6>;
using Vector = Eigen::Matrix<double,6,1>;
using Feature = Eigen::Matrix<double,13,1>;
struct PointMoment {
  Matrix information = Matrix::Zero();
  Vector gradient = Vector::Zero();
  double reward=0;
};
struct Selection {
  Cloud::ConstPtr original;
  Cloud::ConstPtr selected;
  std::vector<int> retained, removed;
  Matrix full=Matrix::Zero(), subset=Matrix::Zero();
  Vector full_gradient=Vector::Zero(), subset_gradient=Vector::Zero();
  double full_reward=0, subset_reward=0, worst=0, weak=0, selection_ms=0;
  double query_ms=0;
  std::size_t queries=0;
  bool fallback=false;
};

class Matcher : public InstrumentedScorer {
public:
  using InstrumentedScorer::InstrumentedScorer;
  std::vector<PointMoment> moments(const Cloud& scan, const Pose& pose) const {
    std::vector<PointMoment> output(scan.size());
    std::vector<TargetGridLeafConstPtr> neighbors;
    neighbors.reserve(7);
    Cloud moved;
    pcl::transformPointCloud(scan,moved,pose);
    const Eigen::Matrix3d rotation=pose.topLeftCorner<3,3>().cast<double>();
    for(std::size_t i=0;i<scan.size();++i) {
      const Eigen::Vector3d source=scan[i].getVector3fMap().cast<double>();
      const Eigen::Vector3d x=moved[i].getVector3fMap().cast<double>();
      target_cells_.getNeighborhoodAtPoint7(moved[i],neighbors);
      if(neighbors.empty()) continue;
      Eigen::Matrix3d curvature=Eigen::Matrix3d::Zero();
      Eigen::Vector3d gradient=Eigen::Vector3d::Zero();
      auto& point=output[i];
      for(const auto* leaf:neighbors) {
        const Eigen::Vector3f offset=(x-leaf->getMean()).cast<float>();
        const Eigen::Matrix3f precision=leaf->getInverseCov().cast<float>();
        const Eigen::Vector3f projected=precision*offset;
        const float b=gauss_d2_;
        const float exponent=std::exp(-.5f*b*offset.dot(projected));
        const float gate=b*exponent;
        if(!(gate>=0.f && gate<=1.f)) continue;
        const float reward=-gauss_d1_*exponent;
        const float scale=-gauss_d1_*gate;
        point.reward+=reward;
        curvature.noalias()+=double(scale)*precision.cast<double>();
        gradient.noalias()+=double(scale)*projected.cast<double>();
      }
      Eigen::Matrix3d cross;
      cross<<0,-source.z(),source.y(),source.z(),0,-source.x(),-source.y(),source.x(),0;
      Eigen::Matrix<double,3,6> jacobian;
      jacobian<<rotation,-rotation*cross/5.;
      point.information.noalias()=jacobian.transpose()*curvature*jacobian;
      point.gradient.noalias()=jacobian.transpose()*gradient;
    }
    return output;
  }

  double nativeDerivatives(const Cloud::ConstPtr& cloud,const Pose& pose,Vector& g,Matrix& h) {
    setInputSource(cloud);
    Cloud moved;
    pcl::transformPointCloud(*cloud,moved,pose);
    Vector x;
    x.head<3>()=pose.topRightCorner<3,1>().cast<double>();
    x.tail<3>()=pose.topLeftCorner<3,3>().eulerAngles(0,1,2).cast<double>();
    return computeDerivatives(g,h,moved,x,true);
  }
};

using Cell=std::array<int,3>;
inline Cell cell(const Point& p,double leaf) {
  return {int(std::floor(p.x/leaf)),int(std::floor(p.y/leaf)),int(std::floor(p.z/leaf))};
}

inline std::vector<int> voxelRepresentatives(const Cloud& points, std::size_t count) {
  double low=.005,high=100.;
  std::vector<int> result;
  for(int trial=0;trial<17;++trial) {
    const double leaf=(low+high)*.5;
    std::map<Cell,std::vector<int>> blocks;
    for(std::size_t i=0;i<points.size();++i) blocks[cell(points[i],leaf)].push_back(i);
    if(blocks.size()<count) { high=leaf; continue; }
    low=leaf;
    result.clear();
    for(const auto& group:blocks) {
      Eigen::Vector3f mean=Eigen::Vector3f::Zero();
      for(int i:group.second) mean+=points[i].getVector3fMap();
      mean/=float(group.second.size());
      result.push_back(*std::min_element(group.second.begin(),group.second.end(),[&](int i,int j){
        return (points[i].getVector3fMap()-mean).squaredNorm()<(points[j].getVector3fMap()-mean).squaredNorm();
      }));
    }
  }
  if(result.empty()) { result.resize(points.size()); std::iota(result.begin(),result.end(),0); }
  std::vector<int> exact;
  for(std::size_t k=0;k<count;++k) exact.push_back(result[k*result.size()/count]);
  return exact;
}

inline std::vector<int> stability(const std::vector<PointMoment>& entries,const Matrix& basis,std::size_t count) {
  const auto n=entries.size();
  std::array<std::vector<int>,6> queues;
  std::array<std::size_t,6> position{};
  std::vector<Vector> energy(n);
  for(std::size_t i=0;i<n;++i)
    energy[i]=(basis.transpose()*entries[i].information*basis).diagonal();
  for(int axis=0;axis<6;++axis) {
    auto& ordered=queues[axis];
    ordered.resize(n); std::iota(ordered.begin(),ordered.end(),0);
    std::sort(ordered.begin(),ordered.end(),[&](int a,int b){
      return energy[a][axis]!=energy[b][axis]?energy[a][axis]>energy[b][axis]:a<b;
    });
  }
  std::vector<int> result;
  std::vector<bool> chosen(n);
  while(result.size()<count) {
    const auto axis=result.size()%6;
    auto& offset=position[axis];
    while(chosen[queues[axis][offset]]) ++offset;
    const int id=queues[axis][offset++];
    chosen[id]=true;
    result.push_back(id);
  }
  return result;
}

inline Selection select(const Matcher& map,const Cloud::ConstPtr& input,const Pose& prediction,
                        std::string method,double fraction,unsigned seed,bool enforce) {
  const auto start=Clock::now();
  Selection result;
  result.original=input;
  result.selected=input;
  const auto n=input->size();
  if(!n || !std::isfinite(fraction) || fraction<=0 || fraction>1 || !prediction.allFinite()) {
    result.fallback=true; return result;
  }
  const auto count=std::clamp<std::size_t>(std::size_t(std::floor(fraction*n)),1,n);
  std::vector<int> ids(n);
  std::iota(ids.begin(),ids.end(),0);
  if(method=="RANDOM") {
    std::shuffle(ids.begin(),ids.end(),std::mt19937(seed));
  } else if(method=="VOXEL") {
    ids=voxelRepresentatives(*input,count);
  }
  if(enforce && method!="M1") {
    ids.resize(count);
  } else {
    const auto query=Clock::now();
    auto points=map.moments(*input,prediction);
    result.queries=n;
    result.query_ms=elapsed(query)*1000;
    for(const auto& p:points) {
      result.full+=p.information;
      result.full_gradient+=p.gradient;
      result.full_reward+=p.reward;
    }
    Eigen::SelfAdjointEigenSolver<Matrix> es(result.full/double(n));
    if(es.info()!=Eigen::Success || es.eigenvalues().maxCoeff()<1e-14) {
      result.fallback=true; result.selection_ms=elapsed(start)*1000; return result;
    }
    const Vector values=es.eigenvalues();
    const Matrix whitener=es.eigenvectors()*values.cwiseMax(values.maxCoeff()*1e-6).cwiseSqrt().cwiseInverse().asDiagonal();
    if(method=="STABLE") ids=stability(points,es.eigenvectors(),count);
    if(method=="M1") {
      std::vector<Feature> features(n);
      std::vector<Cell> bins(n);
      const double reward_scale=std::max(result.full_reward/n,1e-6);
      for(std::size_t i=0;i<n;++i) {
        const auto& p=points[i];
        auto& f=features[i];
        f.head<6>().noalias()=whitener.transpose()*p.gradient;
        f.segment<6>(6)=(whitener.transpose()*p.information*whitener).diagonal();
        f[12]=p.reward/reward_scale;
        bins[i]=cell((*input)[i],.8);
      }
      std::sort(ids.begin(),ids.end(),[&](int a,int b){return bins[a]!=bins[b]?bins[a]<bins[b]:a<b;});
      std::vector<int> retained;
      retained.reserve(count);
      Feature discrepancy=Feature::Zero();
      const double population_per_sample=double(n)/count;
      for(std::size_t k=0;k<count;++k) {
        const auto first=k*n/count, last=(k+1)*n/count;
        Feature local=Feature::Zero();
        for(std::size_t j=first;j<last;++j) local+=features[ids[j]];
        const Feature target=local/population_per_sample;
        const Feature local_mean=local/double(last-first);
        auto cost=[&](int i) {
          return (discrepancy+features[i]-target).squaredNorm()+
            (features[i]-local_mean).squaredNorm();
        };
        int best=ids[first]; double minimum=cost(best);
        for(std::size_t j=first+1;j<last;++j){
          const double score=cost(ids[j]);
          if(score<minimum) {best=ids[j];minimum=score;}
        }
        discrepancy+=features[best]-target;
        retained.push_back(best);
      }
      ids=std::move(retained);
    }
    ids.resize(count);
    for(int id:ids) {
      result.subset+=points[id].information;
      result.subset_gradient+=points[id].gradient;
      result.subset_reward+=points[id].reward;
    }
    Matrix normalized=whitener.transpose()*result.subset*whitener/double(count);
    const double minimum=values.maxCoeff()*1e-6;
    for(int i=0;i<6;++i) {
      if(values[i]>=minimum) continue;
      normalized.row(i).setZero();
      normalized.col(i).setZero();
      normalized(i,i)=1.;
    }
    result.worst=Eigen::SelfAdjointEigenSolver<Matrix>(normalized,Eigen::EigenvaluesOnly).eigenvalues()[0];
    result.weak=values[0]>minimum ? normalized(0,0)*double(count)/n : 0.;
    if(enforce && result.worst<.75) {
      result.fallback=true;
      result.selection_ms=elapsed(start)*1000;
      return result;
    }
  }
  std::sort(ids.begin(),ids.end());
  result.retained=std::move(ids);
  result.removed.reserve(n-count);
  auto reduced=Cloud::Ptr(new Cloud);
  reduced->reserve(count);
  reduced->header=input->header;
  reduced->sensor_origin_=input->sensor_origin_;
  reduced->sensor_orientation_=input->sensor_orientation_;
  std::size_t index=0;
  for(std::size_t i=0;i<n;++i) {
    if(index<result.retained.size() && result.retained[index]==int(i)) {
      reduced->push_back((*input)[i]);
      ++index;
    } else {
      result.removed.push_back(i);
    }
  }
  result.selected=reduced;
  result.selection_ms=elapsed(start)*1000;
  return result;
}
}  // namespace m1
