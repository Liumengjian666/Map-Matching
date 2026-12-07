#pragma once

namespace m3 {
struct Response { double sum=0., max=0.; int leaves=0; };
struct Patch { double reliability=0.; int type=2; };

class Map : public m2::AuditMatcher {
public:
  using AuditMatcher::AuditMatcher;

  std::vector<Response> response(const Cloud& source,const Pose& pose) const {
    Cloud moved;
    pcl::transformPointCloud(source,moved,pose);
    std::vector<Response> out(source.size());
    std::vector<TargetGridLeafConstPtr> leaves;
    leaves.reserve(7);
    for(std::size_t i=0;i<source.size();++i){
      target_cells_.getNeighborhoodAtPoint7(moved[i],leaves);
      for(const auto* leaf:leaves){
        const Eigen::Vector3f offset=(moved[i].getVector3fMap().cast<double>()-leaf->getMean()).cast<float>();
        const Eigen::Matrix3f precision=leaf->getInverseCov().cast<float>();
        const float b=gauss_d2_;
        const float exponent=std::exp(-.5f*b*offset.dot(precision*offset));
        if(!(b*exponent>=0.f && b*exponent<=1.f))continue;
        const float reward=-gauss_d1_*exponent;
        out[i].sum+=reward;
        out[i].max=std::max(out[i].max,double(reward));
        ++out[i].leaves;
      }
    }
    return out;
  }
};

class Patches {
  Cloud::ConstPtr points;
  pcl::KdTreeFLANN<Point> tree;
public:
  explicit Patches(const std::string& path) {
    if(path!="NONE"&&!path.empty()){
      points=load(path);
      tree.setInputCloud(points);
    }
  }
  std::vector<Patch> query(const Cloud& source,const Pose& pose) const {
    std::vector<Patch> out(source.size());
    if(!points||points->empty())return out;
    Cloud moved;
    pcl::transformPointCloud(source,moved,pose);
    std::vector<int> ids(1);
    std::vector<float> distances(1);
    for(std::size_t i=0;i<source.size();++i){
      if(tree.nearestKSearch(moved[i],1,ids,distances)!=1||distances[0]>.12*.12)continue;
      const auto value=(*points)[ids[0]].intensity;
      if(value>1.)out[i]={value-1.,1};
      else if(value>0.)out[i]={value,0};
    }
    return out;
  }
};

inline std::vector<Pose> localBank(const Pose& seed,const m2::Result& weak) {
  std::vector<Pose> out{seed};
  if(!weak.support||!weak.global.valid||weak.global.ambiguous)return out;
  for(int j=0;j<std::min(weak.global.dim,2);++j) {
    const auto direction=weak.global.vectors.col(j);
    for(const float sign:{-.4f,-.2f,.2f,.4f}) {
      Pose pose=seed;
      pose.topRightCorner<3,1>()+=seed.topLeftCorner<3,3>()*(sign*direction.head<3>()).cast<float>();
      const Eigen::Vector3f rotation=(sign/5.*direction.tail<3>()).cast<float>();
      if(rotation.norm()>1e-8f)
        pose.topLeftCorner<3,3>()*=Eigen::AngleAxisf(rotation.norm(),rotation.normalized()).toRotationMatrix();
      out.push_back(pose);
    }
  }
  return out;
}

struct Evaluation {
  std::vector<double> info,difference,value;
  std::vector<Patch> patches;
  std::vector<std::vector<Response>> rewards;
  std::array<std::size_t,3> classes{};
  bool directed=false;
  double geometry_ms=0.,reward_ms=0.,select_ms=0.;
};

inline std::vector<double> ranks(const std::vector<double>& values) {
  std::vector<int> ids(values.size());
  std::iota(ids.begin(),ids.end(),0);
  std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return values[a]<values[b];});
  std::vector<double> result(values.size(),0.);
  for(std::size_t i=0;i<ids.size();) {
    std::size_t end=i+1;
    while(end<ids.size()&&values[ids[end]]==values[ids[i]])++end;
    if(values[ids[i]]>0.)for(auto j=i;j<end;++j)result[ids[j]]=(.5*(i+end)+.5)/ids.size();
    i=end;
  }
  return result;
}

inline Evaluation evaluate(const Cloud& source,const Pose& seed,const std::vector<Pose>& bank,
                           const Map& solver,const Patches& patches,
                           const std::vector<m1::PointMoment>& moments,const m2::Result& weak) {
  Evaluation out;
  out.directed=weak.support&&weak.global.valid&&!weak.global.ambiguous&&weak.global.dim>0;
  auto start=Clock::now();
  out.patches=patches.query(source,seed);
  out.geometry_ms=1000.*elapsed(start);
  start=Clock::now();
  for(const auto& pose:bank)out.rewards.push_back(solver.response(source,pose));
  out.reward_ms=1000.*elapsed(start);
  start=Clock::now();
  out.info.resize(source.size());
  out.difference.resize(source.size());
  out.value.resize(source.size());
  for(std::size_t i=0;i<source.size();++i){
    if(out.directed)out.info[i]=(weak.global.projection.cwiseProduct(moments[i].information)).sum();
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    bool common=bank.size()>1;
    for(const auto& pose:out.rewards) {
      common=common&&pose[i].leaves>0&&pose[i].sum>0.;
      lo=std::min(lo,pose[i].sum);
      hi=std::max(hi,pose[i].sum);
    }
    if(common)out.difference[i]=hi-lo;
  }
  const auto ri=ranks(out.info),rd=ranks(out.difference);
  for(std::size_t i=0;i<source.size();++i){
    auto& patch=out.patches[i];
    if(patch.type==1){
      if(ri[i]>0.||rd[i]>0.)
        out.value[i]=patch.reliability*(out.directed?.5*(ri[i]+rd[i]):rd[i]);
      else patch.type=2;
    }
    ++out.classes[patch.type];
  }
  out.select_ms=1000.*elapsed(start);
  return out;
}

inline std::vector<int> budget(const std::vector<double>& scores,const std::vector<Patch>& patches,
                               const Cloud& source,std::size_t n,bool joint) {
  std::vector<int> ids(scores.size());
  std::iota(ids.begin(),ids.end(),0);
  if(joint){
    if(std::none_of(scores.begin(),scores.end(),[](double score){return score>0.;}))
      return m1::voxelRepresentatives(source,n);
    // Preserve a spatially distributed base inside the fixed budget. This is
    // a sampling safeguard, not a strict spectral lower bound.
    auto base=m1::voxelRepresentatives(source,n/2);
    std::vector<bool> used(scores.size(),false);
    for(int i:base)used[i]=true;
    std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){
      if(scores[a]!=scores[b])return scores[a]>scores[b];
      return patches[a].type<patches[b].type;
    });
    for(int i:ids)if(!used[i]&&base.size()<n)base.push_back(i);
    return base;
  }
  std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return scores[a]>scores[b];});
  ids.resize(n);
  return ids;
}

inline void visual(const fs::path& file,const Cloud& source,const Evaluation& result,int kind) {
  std::ofstream stream(file,std::ios::binary);
  for(std::size_t i=0;i<source.size();++i)
    if(result.patches[i].type==kind){
      const float xyz[]{source[i].x,source[i].y,source[i].z};
      stream.write(reinterpret_cast<const char*>(xyz),sizeof(xyz));
    }
  if(!stream)throw std::runtime_error("M3 visualization write failed");
}

struct Observation {
  fs::path out;
  Map matcher;
  Patches patches;
  std::ofstream csv;
  bool draw;
  Observation(const fs::path& output, const Cloud::ConstPtr& target,const std::string& patch,bool visualize)
    :out(output),matcher(target,1.f),patches(patch),csv(out/"m3.csv"),draw(visualize){
    csv<<"frame,stamp_ns,m2_state,directed,source,raw_source,candidates,base,micro,unknown,structure_queries,ndt_queries,geometry_ms,reward_ms,selection_ms,visual_ms,total_ms\n";
  }
  void before(int frame,unsigned long long ns,const Pose& pose,const Cloud& cloud,const Cloud& raw,
              const std::vector<m1::PointMoment>& moments,const m2::Result& weak){
    const auto start=Clock::now();
    const auto bank=localBank(pose,weak);
    const auto result=evaluate(cloud,pose,bank,matcher,patches,moments,weak);
    const auto draw_start=Clock::now();
    if(draw)for(int kind=0;kind<3;++kind)
      visual(out/(std::to_string(ns)+"_m3_"+std::to_string(kind)+".xyz"),cloud,result,kind);
    csv<<frame<<','<<ns<<','<<m2::name(weak.state)<<','<<result.directed<<','<<cloud.size()<<','<<raw.size()<<','<<bank.size()<<','
       <<result.classes[0]<<','<<result.classes[1]<<','<<result.classes[2]<<','<<cloud.size()<<','<<cloud.size()*bank.size()<<','
       <<result.geometry_ms<<','<<result.reward_ms<<','<<result.select_ms<<','<<1000.*elapsed(draw_start)<<','
       <<1000.*elapsed(start)<<'\n'<<std::flush;
  }
};

inline int fixed(const fs::path& fixture,const fs::path& out) {
  fs::create_directories(out);
  std::ifstream input(fixture);
  std::ofstream scores(out/"scores.csv"),quality(out/"quality.csv"),points(out/"points.csv"),pairs(out/"pairs.csv"),timing(out/"time.csv");
  scores<<std::setprecision(12)<<"case,map,resolution,method,candidate,x,y,z,sum,max_leaf,mean_leaves,hit_fraction,n\n";
  quality<<"case,map,resolution,method,n,micro,base,unknown,joint_dim,weak_raw,weak_normalized,strong_raw,strong_normalized,strong_min_raw,strong_min_normalized\n";
  points<<"case,map,resolution,source_id,x,y,z,patch,reliability,information,difference,value,selected\n";
  pairs<<"case,map,resolution,method,candidate_a,candidate_b,mean_a_minus_b\n";
  timing<<"case,map,resolution,queries,patch_ms,reward_ms,value_ms,total_ms\n";
  std::string tag,map_name,mode,target,scan,patch,filename,key,last_key,last_patch;
  float resolution;
  std::size_t count;
  std::ofstream(out/"raw_support.csv")<<"case,raw_count,raw_base,raw_micro,raw_unknown,native_count,native_base,native_micro,native_unknown\n";
  std::unique_ptr<Map> solver;
  std::unique_ptr<Patches> structures;
  while(input>>tag>>map_name>>resolution>>mode>>target>>scan>>patch>>count){
    key=target+std::to_string(resolution);
    if(last_key!=key){solver=std::make_unique<Map>(load(target),resolution);last_key=key;}
    if(last_patch!=patch){structures=std::make_unique<Patches>(patch);last_patch=patch;}
    const auto raw=load(scan);
    const auto cloud=mode=="RAW"?downsample(raw):raw;
    std::vector<Pose> bank;
    std::vector<std::string> labels;
    for(std::size_t j=0;j<count;++j){input>>filename;labels.push_back(filename);bank.push_back(readPose(input));}
    if(bank.empty()||cloud->size()<10)throw std::runtime_error("M3 fixture lacks data");
    const auto start=Clock::now();
    const auto moments=solver->moments(*cloud,bank.front());
    const auto full=m2::summarize(moments);
    const auto weak=m2::evaluate(full);
    if(labels[0]=="seed_auto"){
      const auto probes=localBank(bank[0],weak);
      for(std::size_t j=1;j<probes.size();++j){
        bank.push_back(probes[j]);
        labels.push_back("probe"+std::to_string(j));
      }
    }
    const auto evaluation=evaluate(*cloud,bank.front(),bank,*solver,*structures,moments,weak);
    if(map_name=="annular15"){
      const auto raw_hits=structures->query(*raw,bank.front());
      std::array<std::size_t,3> classes{};
      for(const auto& patch:raw_hits)++classes[patch.type];
      std::ofstream out_raw(out/"raw_support.csv",std::ios::app);
      out_raw<<tag<<','<<raw->size()<<','<<classes[0]<<','<<classes[1]<<','<<classes[2]<<','
             <<cloud->size()<<','<<evaluation.classes[0]<<','<<evaluation.classes[1]<<','<<evaluation.classes[2]<<'\n';
    }
    const auto n=cloud->size()/2;
    auto complete=std::vector<int>(cloud->size());
    std::iota(complete.begin(),complete.end(),0);
    auto section=std::vector<std::pair<std::string,std::vector<int>>>{};
    section.push_back({"A_FULL",complete});
    section.push_back({"B_VOXEL",m1::voxelRepresentatives(*cloud,n)});
    section.push_back({"C_M1",m1::select(*solver,cloud,bank.front(),"M1",.50,729,false).retained});
    section.push_back({"D_WEAK",budget(evaluation.info,evaluation.patches,*cloud,n,false)});
    section.push_back({"E_DIFFERENCE",budget(evaluation.difference,evaluation.patches,*cloud,n,false)});
    section.push_back({"F_M3",budget(evaluation.value,evaluation.patches,*cloud,n,true)});
    const m1::Matrix strong=m1::Matrix::Identity()-(evaluation.directed?weak.global.projection:m1::Matrix::Zero());
    const m1::Matrix complement=m1::Matrix::Identity()-strong;
    auto trace=[](const m1::Matrix& a,const m1::Matrix& b){return a.cwiseProduct(b).sum();};
    const auto full_strong=(strong*full.sum*strong).eval();
    Eigen::SelfAdjointEigenSolver<m1::Matrix> eig(full_strong);
    m1::Matrix whiten=m1::Matrix::Zero();
    int nullity=0;
    for(int j=0;j<6;++j){
      const auto lambda=eig.eigenvalues()[j];
      if(lambda>1e-7*eig.eigenvalues().maxCoeff())
        whiten.noalias()+=eig.eigenvectors().col(j)*eig.eigenvectors().col(j).transpose()/std::sqrt(lambda);
      else ++nullity;
    }
    for(const auto& arm:section){
      const auto& ids=arm.second;
      if(ids.empty())throw std::runtime_error("M3 empty selection "+arm.first);
      const auto selected=m2::summarize(moments,&ids);
      std::array<std::size_t,3> classes{};
      for(const auto id:ids)++classes[evaluation.patches[id].type];
      const double factor=double(full.count)/ids.size();
      const auto wi=trace(full.sum,complement);
      const auto si=trace(full.sum,strong);
      const double wr=wi>0.?trace(selected.sum,complement)/wi:-1.;
      const double sr=si>0.?trace(selected.sum,strong)/si:-1.;
      Eigen::SelfAdjointEigenSolver<m1::Matrix> kept(whiten*(strong*selected.sum*strong)*whiten);
      const double min= nullity<6 ? kept.eigenvalues()[nullity] : -1.;
      quality<<tag<<','<<map_name<<','<<resolution<<','<<arm.first<<','<<ids.size()<<','<<classes[1]<<','<<classes[0]<<','<<classes[2]<<','
             <<(evaluation.directed?weak.global.dim:0)<<','<<wr<<','<<(wr>=0.?wr*factor:-1.)<<','<<sr<<','<<sr*factor<<','<<min<<','<<min*factor<<'\n';
      std::vector<double> reward(bank.size());
      for(std::size_t j=0;j<bank.size();++j){
        double maximum=0.;int leaves=0,hits=0;
        for(const auto id:ids){
          const auto& term=evaluation.rewards[j][id];
          reward[j]+=term.sum;maximum+=term.max;leaves+=term.leaves;hits+=(term.leaves>0);
        }
        reward[j]/=ids.size();
        const auto& pose=bank[j];
        scores<<tag<<','<<map_name<<','<<resolution<<','<<arm.first<<','<<labels[j]<<','<<pose(0,3)<<','<<pose(1,3)<<','<<pose(2,3)<<','
              <<reward[j]<<','<<maximum/ids.size()<<','<<double(leaves)/ids.size()<<','<<double(hits)/ids.size()<<','<<ids.size()<<'\n';
      }
      for(std::size_t a=0;a<bank.size();++a)for(std::size_t b=a+1;b<bank.size();++b)
        pairs<<tag<<','<<map_name<<','<<resolution<<','<<arm.first<<','<<labels[a]<<','<<labels[b]<<','<<reward[a]-reward[b]<<'\n';
      if(arm.first=="F_M3"){
        std::vector<bool> mask(cloud->size(),false);
        for(const auto i:ids)mask[i]=true;
        for(std::size_t i=0;i<cloud->size();++i){
          const auto& p=(*cloud)[i];
          points<<tag<<','<<map_name<<','<<resolution<<','<<i<<','<<p.x<<','<<p.y<<','<<p.z<<','<<evaluation.patches[i].type<<','
                <<evaluation.patches[i].reliability<<','<<evaluation.info[i]<<','<<evaluation.difference[i]<<','<<evaluation.value[i]<<','<<mask[i]<<'\n';
        }
      }
    }
    timing<<tag<<','<<map_name<<','<<resolution<<','<<cloud->size()*(bank.size()+1)<<','<<evaluation.geometry_ms<<','
          <<evaluation.reward_ms<<','<<evaluation.select_ms<<','<<1000.*elapsed(start)<<'\n'<<std::flush;
  }
  return 0;
}
} // namespace m3
