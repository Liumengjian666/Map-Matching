#pragma once
#include "attributes.hpp"
#include <pcl/kdtree/kdtree_flann.h>
#include <unordered_set>

namespace cdma {

struct KeyIndex { size_t hash,index; };
struct Rank { double score; size_t hash, first; };

struct Selection {
  bievr::Pointcloud points;
  bool fallback=false;
  std::vector<std::pair<size_t,size_t>> dense;
  size_t base=0, target=0;
};

class Pool {
 public:
  Pool(const bievr::BIEVRMap& map,const LocalPose& seed,const bievr::Pointcloud& points)
      : map_(map), points_(points), hits_(points.size()) {
    tbb::parallel_for(tbb::blocked_range<size_t>(0,hits_.size()),[&](const auto& r) {
      for(size_t i=r.begin();i<r.end();++i) hits_[i]={map_.hashIndex(seed*points[i]),i};
    });
    tbb::parallel_sort(hits_.begin(),hits_.end(),[](const auto& a,const auto& b) {
      return std::tie(a.hash,a.index)<std::tie(b.hash,b.index);
    });
    for(size_t i=0;i<hits_.size();){
      size_t end=i+1;
      while(end<hits_.size()&&hits_[end].hash==hits_[i].hash) ++end;
      ends_.emplace(i,end);
      ranks_.push_back({0.,hits_[i].hash,i});
      i=end;
    }
    tbb::parallel_for(tbb::blocked_range<size_t>(0,ranks_.size()),[&](const auto& r) {
      for(size_t j=r.begin();j<r.end();++j){
        auto& rank=ranks_[j];
        if(const auto* voxel=map_.getVoxel(rank.hash)) {
          if(capacity(rank))rank.score=voxel->mean_img_dist_;
        }
      }
    });
    tbb::parallel_sort(ranks_.begin(),ranks_.end(),[](const auto& a,const auto& b){return a.score>b.score;});
  }
  size_t capacity(const Rank& r) const { return ends_.at(r.first)-r.first-1; }
  size_t slots() const {return std::min(size_t(300),ranks_.size());}
  const std::vector<Rank>& ranks() const {return ranks_;}

  Selection select(const Table* table,const Eigen::Vector3d& direction,bool equal) const {
    auto ranked=ranks_;
    if(table){
      std::vector<std::pair<double,Rank>> known;
      std::vector<size_t> positions;
      for(size_t i=0;i<ranked.size();++i){
        const auto& r=ranked[i];
        if(!capacity(r))continue;
        if(const auto* attr=table->find(r.hash)) {
          known.push_back({attr->score(direction),r});
          positions.push_back(i);
        }
      }
      std::sort(known.begin(),known.end(),[](const auto& a,const auto& b){
        return a.first==b.first?a.second.hash<b.second.hash:a.first>b.first;
      });
      for(size_t i=0;i<known.size();++i)ranked[positions[i]]=known[i].second;
    }
    Selection s;
    s.base=ranks_.size();
    size_t budget=0,capacity_sum=0;
    for(size_t i=0;i<slots();++i){
      budget+=capacity(ranks_[i]);
      capacity_sum+=capacity(ranked[i]);
    }
    s.target=s.base+budget;
    if(equal&&capacity_sum<budget){
      ranked=ranks_;
      capacity_sum=budget;
      s.fallback=true;
    }
    size_t excess=equal?budget:capacity_sum;
    std::vector<Rank> fine;
    std::unordered_map<size_t,size_t> kept;
    for(size_t i=0;i<slots();++i){
      const auto& rank=ranked[i];
      const size_t n=std::min(capacity(rank),excess);
      excess-=n;
      if(n){kept.emplace(rank.first,n); s.dense.push_back({rank.hash,n});}
      // At original slots retain the singleton in the fine block exactly as the author does.
      if(!equal||n||!table||s.fallback) fine.push_back(rank);
    }
    std::sort(fine.begin(),fine.end(),[](const auto& a,const auto& b){return a.hash<b.hash;});
    s.points.resize(s.base+(equal?budget:capacity_sum));
    size_t index=0;
    std::unordered_set<size_t> is_fine;
    for(const auto& rank:fine){
      is_fine.insert(rank.first);
      const auto found=kept.find(rank.first);
      const size_t extra=found==kept.end()?0:found->second;
      for(size_t i=rank.first;i<=rank.first+extra;++i)
        s.points[index++]=points_[hits_[i].index];
    }
    for(const auto& rank:ranked)
      if(!is_fine.count(rank.first)) s.points[index++]=points_[hits_[rank.first].index];
    if(index!=s.points.size()) throw std::runtime_error("Envelope count mismatch");
    return s;
  }
 private:
  const bievr::BIEVRMap& map_;
  const bievr::Pointcloud& points_;
  std::vector<KeyIndex> hits_;
  std::unordered_map<size_t,size_t> ends_;
  std::vector<Rank> ranks_;
};

struct GeometryAxis {Eigen::Vector3d d=Eigen::Vector3d::Constant(closure::nan);size_t points=0;double ratio=closure::nan;};

GeometryAxis mapAxis(const Cloud::ConstPtr& target,const Eigen::Vector3d& position) {
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  Point center;
  center.getVector3fMap()=position.cast<float>();
  std::vector<int> ids;
  std::vector<float> ranges;
  tree.radiusSearch(center,16.,ids,ranges);
  GeometryAxis a;
  a.points=ids.size();
  if(ids.size()<100) return a;
  Eigen::Vector3d sum=Eigen::Vector3d::Zero();
  Eigen::Matrix3d second=Eigen::Matrix3d::Zero();
  for(int i:ids){
    const Eigen::Vector3d p=(*target)[i].getVector3fMap().cast<double>()-position;
    sum+=p;
    second.noalias()+=p*p.transpose();
  }
  const auto n=double(ids.size());
  const Eigen::Vector3d mean=sum/n;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(second/n-mean*mean.transpose());
  if(eig.info()!=Eigen::Success||eig.eigenvalues()(1)<=0) return a;
  a.ratio=eig.eigenvalues()(2)/eig.eigenvalues()(1);
  if(a.ratio>2.) a.d=eig.eigenvectors().col(2);
  return a;
}

inline std::string vectorCsv(const Eigen::Vector3d& v) {
  std::ostringstream out;
  out<<v.transpose().format(Eigen::IOFormat(16,0,","));
  return out.str();
}

struct TimedFit {
  Selection selected;
  LocalPose pose=LocalPose::Identity();
  double selection=0,match=0;
  int support=0;
};

template<class Select>
TimedFit match(const bievr::BIEVRMap& map,const LocalPose& seed,Select get) {
  TimedFit out;
  auto started=Clock::now();
  out.selected=get();
  out.selection=elapsedMs(started);
  started=Clock::now();
  bievr::LsqRegistration solve(map,out.selected.points);
  out.pose=solve.computeTransformation(seed);
  out.match=elapsedMs(started);
  out.support=solve.numEffectivePoints();
  return out;
}

inline long rssKiB() {
  std::ifstream read("/proc/self/status");
  for(std::string line;std::getline(read,line);){
    if(line.rfind("VmRSS:",0)==0) return std::stol(line.substr(6));
  }
  throw std::runtime_error("Unable to read RSS");
}

class Probe {
 public:
  Probe(const std::string& out,const std::string& attributes)
      : rss_before_(rssKiB()), a_(attributes+"/attr_A.bin"),rss_a_(rssKiB()),b_(attributes+"/attr_B.bin"),
        fixed_(out+"/fixed.csv"), charts_(out+"/ranks.csv"),direction_(out+"/direction.csv"),timing_(out+"/timing.csv") {
    std::ofstream mem(out+"/rss.csv");
    mem<<"rss_before_KiB,rss_after_A_KiB,rss_after_AB_KiB,A_bytes,B_bytes\n"
       <<rss_before_<<','<<rss_a_<<','<<rssKiB()<<','<<a_.bytes()<<','<<b_.bytes()<<'\n';
    if(!fixed_||!charts_||!direction_||!timing_||!mem) throw std::runtime_error("CDMA output directory missing");
    fixed_<<std::setprecision(16)<<"site,frame,stamp_ns,axis_mode,group,arm,source,selected,id_target,base_slots,dense_used,capacity_fallback,seed_valid,end_valid,last_lm,weak,strong,rotation_info,rotation_update_rad,x,y,z\n";
    charts_<<std::setprecision(16)<<"site,frame,axis_mode,train,key,mid,train_score,hold_score,capacity,ID_extra,slot_extra,equal_extra\n";
    direction_<<std::setprecision(16)<<"site,frame,stamp_ns,m2_state,m2_dim,m2_qualified,m2_x,m2_y,m2_z,map_pca_count,map_pca_ratio,pca_x,pca_y,pca_z,m2_ms,seed_x,seed_y,seed_z,seed_qx,seed_qy,seed_qz,seed_qw\n";
    timing_<<std::setprecision(16)<<"site,frame,axis_mode,rep,arm,position_in_pair,select_ms,match_ms,total_ms,selected,last_lm\n";
  }

  void run(const std::string& site,size_t frame,Stamp stamp,const bievr::Pointcloud& high,const Pose& guess,
           const bievr::BIEVRMap& map,Native& native,const Cloud::ConstPtr& target) {
    const LocalPose seed(guess.cast<double>());
    Stats m2;
    auto start=Clock::now();
    native.inspect(cloudOf(high),guess,guess,m2);
    const double m2_ms=elapsedMs(start);
    const bool ok=m2.m2=="DEGENERATE"&&m2.weak_dim==1&&m2.weak.norm()>.5;
    Eigen::Vector3d m2_axis=Eigen::Vector3d::Constant(closure::nan);
    if(ok)m2_axis=m2.weak.cast<double>().normalized();
    const auto pca=mapAxis(target,seed.translation());
    const Eigen::Quaterniond seed_q(seed.linear());
    direction_<<site<<','<<frame<<','<<stamp<<','<<m2.m2<<','<<m2.weak_dim<<','<<ok<<','
        <<vectorCsv(m2_axis)<<','<<pca.points<<','<<pca.ratio<<','<<vectorCsv(pca.d)<<','<<m2_ms<<','
        <<vectorCsv(seed.translation())<<','<<vectorCsv(seed_q.vec())<<','<<seed_q.w()<<'\n';
    const auto idChoice=[&]{
      Selection id;
      bievr::Pointcloud coarse,fine;
      bievr::sampleInformed(map,seed,high,coarse,fine,.1,300);
      id.points=fine+coarse;
      id.target=id.points.size();
      return id;
    };
    const auto author=idChoice();
    const Pool pool(map,seed,high);
    const auto id=pool.select(nullptr,m2_axis,false);
    if(id.points.size()!=author.points.size()||!id.points.data().topRows(3).isApprox(author.points.data().topRows(3),0.))
      throw std::runtime_error("Shadow pool is not the original ID sample");

    if(site=="Shield1"){
      const Eigen::Vector3d oracle=Eigen::Vector3d(.975002,.22058,-.0267369).normalized();
      compare(site,frame,stamp,"ideal",oracle,high,seed,map,pool,id,idChoice);
    }
    if(ok) compare(site,frame,stamp,"online",m2_axis,high,seed,map,pool,id,idChoice);
    else {
      const auto fit=match(map,seed,idChoice);
      record(site,frame,stamp,"online","A","ID_FALLBACK",high.size(),fit,seed,map,m2_axis,id.base);
    }
  }

 private:
  long rss_before_;
  Table a_;
  long rss_a_;
  Table b_;
  std::ofstream fixed_,charts_,direction_,timing_;

  void record(const std::string& site,size_t frame,Stamp stamp,const char* mode,const char* group,
              const char* arm,size_t source,const TimedFit& fit,const LocalPose& seed,
              const bievr::BIEVRMap& map,const Eigen::Vector3d& axis,size_t base){
    const auto& sel=fit.selected;
    const auto ini=closure::rating(map,seed,sel.points,axis,axis);
    const auto end=closure::rating(map,fit.pose,sel.points,axis,axis);
    fixed_<<site<<','<<frame<<','<<stamp<<','<<mode<<','<<group<<','<<arm<<','<<source<<','<<sel.points.size()<<','
       <<sel.target<<','<<base<<','<<sel.dense.size()<<','<<sel.fallback<<','<<ini.valid<<','<<end.valid<<','<<fit.support<<','
       <<ini.weak<<','<<ini.strong<<','<<ini.rotation<<','
       <<Eigen::AngleAxisd(seed.linear().transpose()*fit.pose.linear()).angle()<<','<<vectorCsv(fit.pose.translation())<<'\n';
  }

  template<class ID>
  void compare(const std::string& site,size_t frame,Stamp stamp,const char* mode,const Eigen::Vector3d& axis,
               const bievr::Pointcloud& high,const LocalPose& seed,const bievr::BIEVRMap& map,
               const Pool& pool,const Selection& id,ID idChoice){
    TimedFit first_id,first_equal;
    for(int rep=0;rep<7;++rep){
      for(int order=0;order<2;++order){
        const bool is_id=(rep%2==order);
        auto fit=is_id?match(map,seed,idChoice):match(map,seed,[&]{return Pool(map,seed,high).select(&a_,axis,true);});
        timing_<<site<<','<<frame<<','<<mode<<','<<rep<<','<<(is_id?"ID":"EQUAL")<<','<<order<<','
          <<fit.selection<<','<<fit.match<<','<<fit.selection+fit.match<<','<<fit.selected.points.size()<<','<<fit.support<<'\n';
        if(rep==0){
          if(is_id)first_id=std::move(fit);
          else first_equal=std::move(fit);
        }
      }
    }
    if(first_equal.selected.points.size()!=id.points.size()) throw std::runtime_error("unequal strict budget");
    first_id.selected.dense=id.dense;
    record(site,frame,stamp,mode,"-","ID",high.size(),first_id,seed,map,axis,id.base);
    for(int g=0;g<2;++g){
      const auto& train=g?b_:a_;
      const auto& hold=g?a_:b_;
      auto equal=g?match(map,seed,[&]{return pool.select(&train,axis,true);}):std::move(first_equal);
      const auto slot=match(map,seed,[&]{return pool.select(&train,axis,false);});
      const char* label=g?"B":"A";
      record(site,frame,stamp,mode,label,"EQUAL",high.size(),equal,seed,map,axis,id.base);
      record(site,frame,stamp,mode,label,"SLOTS",high.size(),slot,seed,map,axis,id.base);
      const std::map<size_t,size_t> id_n(id.dense.begin(),id.dense.end());
      const std::map<size_t,size_t> equal_n(equal.selected.dense.begin(),equal.selected.dense.end());
      const std::map<size_t,size_t> slot_n(slot.selected.dense.begin(),slot.selected.dense.end());
      for(const auto& rank:pool.ranks()){
        if(!pool.capacity(rank)) continue;
        const auto* fit=train.find(rank.hash);
        const auto* test=hold.find(rank.hash);
        const auto count=[&](const auto& n){const auto it=n.find(rank.hash);return it==n.end()?0:it->second;};
        charts_<<site<<','<<frame<<','<<mode<<','<<label<<','<<rank.hash<<','<<rank.score<<','
            <<(fit?fit->score(axis):closure::nan)<<','<<(test?test->score(axis):closure::nan)<<','
            <<pool.capacity(rank)<<','<<count(id_n)<<','<<count(slot_n)<<','<<count(equal_n)<<'\n';
      }
    }
  }
};

}  // namespace cdma
