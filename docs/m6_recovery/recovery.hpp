#pragma once

#include <pcl/search/kdtree.h>
#include <tbb/parallel_reduce.h>
#include <tbb/blocked_range.h>
#include <array>
#include <numeric>

namespace recovery {
using Points = bievr::Pointcloud;
constexpr double spacing = .2;
constexpr int half_slots = 11;
constexpr int minimum = 250;
constexpr size_t scoring_budget = 1400;
constexpr double cap = .005;  // Huber energy at the author's 0.1 m scale.
constexpr Stamp second = 1000000000ULL;

struct Score {
  double loss = 1.;
  size_t support = 0;
};
inline Score heightScore(const bievr::BIEVRMap& map, const Points& source, const LocalPose& pose) {
  if (source.empty() || !pose.matrix().allFinite()) return {};
  const auto raw = tbb::parallel_deterministic_reduce(
      tbb::blocked_range<size_t>(0, source.size(), 256), std::pair<double,size_t>{},
      [&](const auto& interval, auto sum) {
        for (size_t i = interval.begin(); i != interval.end(); ++i) {
          const Eigen::Vector3d x = pose * source[i];
          size_t hash = map.hashIndex(x);
          const auto* voxel = map.getVoxel(hash);
          if (!voxel && map.nearestVoxel(x, hash)) voxel = map.getVoxel(hash);
          double height, dx, dy;
          double loss = cap;
          if (voxel) {
            const Eigen::Vector3d y = voxel->T_C_W_ * x;
            if (bievr::sampleValueAndGradient(voxel,y.x()*map.inv_px_size,y.y()*map.inv_px_size,height,dx,dy) &&
                std::isfinite(height) && std::isfinite(dx) && std::isfinite(dy)) {
              const double r = y.z() - height;
              loss = std::min(cap, .5*r*r);
              ++sum.second;
            }
          }
          sum.first += loss;
        }
        return sum;
      }, [](auto a, auto b) { return std::make_pair(a.first+b.first,a.second+b.second); });
  return {raw.first/double(source.size()), raw.second};
}
inline Points pool(const Points& chosen) {
  const size_t count = std::min(scoring_budget, chosen.size());
  Points out;
  out.resize(count);
  for (size_t i=0; i<count; ++i) out[i]=chosen[i*chosen.size()/count];
  return out;
}

struct Evidence {
  Points points;
  LocalPose previous_from_current = LocalPose::Identity();
};
struct Anchor {
  Points points;
  std::unique_ptr<Tracker> propagation;
  Pose start;
  Stamp stamp;
};
struct History {
  std::deque<Anchor> anchors;
  template<class ImuBatch>
  std::vector<Evidence> propagate(const ImuBatch& samples, Stamp stamp) {
    while (!anchors.empty() && stamp - anchors.front().stamp > 350000000ULL) anchors.pop_front();
    std::vector<Evidence> past;
    if(samples.empty()) { anchors.clear(); return past; }
    for (auto& anchor : anchors) {
      for (const auto& sample : samples) {
        if(sample.t>anchor.stamp) anchor.propagation->predict(rosTime(sample.t),sample.acc,sample.gyro);
      }
      const LocalPose at_past(anchor.start.cast<double>());
      const LocalPose at_now(anchor.propagation->matrix().cast<double>());
      past.push_back({anchor.points,at_past.inverse()*at_now});
    }
    return past;
  }
  void keep(Points points, Tracker& tracker, Registration::Ptr& registration, Stamp stamp) {
    if(points.empty()) return;
    anchors.push_back({std::move(points),tracker.r2_fork(registration),tracker.matrix(),stamp});
    if(anchors.size()>2) anchors.pop_front();
  }
};

struct Risk {
  Stamp last_bank = 0;
  bool pending = false;
  std::deque<double> support;
  std::string observe(double fraction, double nis, double shift, bool accepted) {
    const double high = support.empty() ? fraction : *std::max_element(support.begin(),support.end());
    support.push_back(fraction);
    if(support.size()>3) support.pop_front();
    if(!accepted) { pending=true; return "F_REJECT"; }
    if(high>0. && fraction<.75*high) { pending=true; return "F_SUPPORT_DROP"; }
    if(shift>.25 && nis>frontend::chi2_6_99/2.) { pending=true; return "F_INNOVATION"; }
    if(pending) return "F_UNRESOLVED";
    return "F_STABLE";
  }
  void normal() { pending=false; support.clear(); }
  bool allow(Stamp stamp) const { return !last_bank || stamp-last_bank>=second; }
};

inline std::optional<Eigen::Vector3d> searchAxis(pcl::search::KdTree<Point>& index,
       const Cloud::ConstPtr& map, const LocalPose& seed, const V3& weak, const V3& velocity) {
  if(!index.getInputCloud()) index.setInputCloud(map);
  Point center;
  center.getVector3fMap()=seed.translation().cast<float>();
  std::vector<int> rows;
  std::vector<float> distance;
  index.radiusSearch(center,16.,rows,distance);
  if(rows.size()<minimum)return {};
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();
  Eigen::Matrix3d second_moment=Eigen::Matrix3d::Zero();
  for (int i:rows) {
    const Eigen::Vector3d x=(*map)[i].getVector3fMap().cast<double>()-seed.translation();
    mean+=x;
    second_moment+=x*x.transpose();
  }
  mean/=rows.size();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> pca(second_moment/double(rows.size())-mean*mean.transpose());
  if(pca.info()!=Eigen::Success || pca.eigenvalues()(2)<=2*pca.eigenvalues()(1))return {};
  const Eigen::Vector3d axis=pca.eigenvectors().col(2);
  constexpr double alignment=.8660254037844386;  // 30 degrees.
  if(weak.norm()>.9f && std::abs(axis.dot(weak.cast<double>()))>=alignment) return weak.cast<double>();
  if(velocity.norm()>.5f && std::abs(axis.dot(velocity.normalized().cast<double>()))>=alignment) return axis;
  return {};
}

struct Candidate {
  int slot = 0;
  LocalPose pose = LocalPose::Identity();
  Score now;
  std::array<Score,2> historical{};
  double temporal = 1.;
  bool viable = false;
  bool temporal_viable = false;
};
inline void score(Candidate& candidate, const bievr::BIEVRMap& map, const Points& points,
                  const std::vector<Evidence>& past, double& single_ms, double& past_ms) {
  auto start=Clock::now();
  candidate.now=heightScore(map,points,candidate.pose);
  candidate.viable=candidate.now.support>=minimum;
  single_ms+=elapsedMs(start);
  start=Clock::now();
  candidate.temporal_viable=candidate.viable && past.size()==2;
  candidate.temporal=candidate.now.loss;
  for(size_t i=0;i<past.size();++i){
    candidate.historical[i]=heightScore(map,past[i].points,candidate.pose*past[i].previous_from_current.inverse());
    candidate.temporal+=candidate.historical[i].loss;
    candidate.temporal_viable &= candidate.historical[i].support>=minimum;
  }
  candidate.temporal/=1+past.size();
  past_ms+=elapsedMs(start);
}
inline std::vector<size_t> peaks(const std::vector<Candidate>& slots,bool temporal) {
  std::vector<size_t> values;
  const auto loss=[&](size_t i){
    const auto& s=slots[i];
    return temporal ? (s.temporal_viable?s.temporal:1.) : (s.viable?s.now.loss:1.);
  };
  for(size_t i=0;i<slots.size();++i) {
    if(loss(i)<1. && (!i || loss(i)<loss(i-1)) &&
       (i+1==slots.size() || loss(i)<loss(i+1))) values.push_back(i);
  }
  std::stable_sort(values.begin(),values.end(),[&](auto i,auto j){return loss(i)<loss(j);});
  if(values.size()>2) values.resize(2);
  return values;
}
inline bool distinct(const Candidate& a,const Candidate& b) {
  return (a.pose.translation()-b.pose.translation()).norm()>=spacing;
}
inline Candidate slotAt(const LocalPose& fit,const LocalPose& prior,const Eigen::Vector3d& axis,int slot) {
  Candidate candidate;
  candidate.slot=slot;
  candidate.pose=fit;
  candidate.pose.translation()+=axis*(axis.dot(prior.translation()-fit.translation())+slot*spacing);
  return candidate;
}
inline bool bounded(const LocalPose& candidate,const LocalPose& prior,const Eigen::Vector3d& axis) {
  return candidate.matrix().allFinite() &&
         std::abs(axis.dot(candidate.translation()-prior.translation())) <= half_slots*spacing+1e-6;
}
}
