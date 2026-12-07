#pragma once

#include <bievr_lio/bievr_map.h>
#include <bievr_lio/ls_optimizer.h>
#include <bievr_lio/preprocess.h>
#include <tbb/global_control.h>

namespace m3r2 {

inline bievr::BIEVRMap::Config config(double pixel){
  bievr::BIEVRMap::Config c;
  c.px_size=pixel;
  c.max_size=1500000;
  c.weighted=true;
  c.smooth=true;
  return c;
}

struct Sample {
  double mid=0., residual=0., plane_residual=0.;
  Eigen::Vector3d tangent=Eigen::Vector3d::Zero();
  Eigen::Vector3d normal=Eigen::Vector3d::Zero();
  bool valid=false;
};

class FrozenMap {
  bievr::BIEVRMap map_;
public:
  std::size_t points=0, batches=0, voxels=0;
  double build_ms=0.;
  explicit FrozenMap(const fs::path& file,double resolution=.05):map_(config(resolution)){
    const auto start=Clock::now();
    std::ifstream stream(file,std::ios::binary);
    if(!stream)throw std::runtime_error("M3-R2 missing mapping data: "+file.string());
    std::uint32_t count=0;
    while(stream.read(reinterpret_cast<char*>(&count),sizeof(count))){
      if(count==0||count>300000)throw std::runtime_error("invalid batch size");
      std::vector<float> input(4*count);
      if(!stream.read(reinterpret_cast<char*>(input.data()),input.size()*sizeof(float)))
        throw std::runtime_error("truncated mapping batch");
      bievr::Pointcloud cloud;
      cloud.resize(count);
      std::vector<double> ranges(count);
      for(std::size_t i=0;i<count;++i){
        cloud[i]=Eigen::Map<const Eigen::Vector3f>(input.data()+4*i).cast<double>();
        ranges[i]=input[4*i+3];
      }
      map_.integratePoints(cloud,&ranges);
      points+=count;
      ++batches;
    }
    if(!stream.eof()||stream.gcount()!=0||!batches)
      throw std::runtime_error("mapping asset does not end at a batch boundary");
    voxels=map_.size();
    build_ms=1000.*elapsed(start);
  }

  Sample at(const Eigen::Vector3d& p) const {
    Sample out;
    auto key=map_.hashIndex(p);
    const auto* voxel=map_.getVoxel(key);
    // Sampling uses the containing cell, matching the author. Registration
    // may use the author's nearest valid voxel when the containing one is absent.
    if(voxel)out.mid=voxel->mean_img_dist_;
    if(!voxel){
      if(!map_.nearestVoxel(p,key))return out;
      voxel=map_.getVoxel(key);
    }
    if(!voxel)return out;
    const auto q=voxel->T_C_W_*p;
    double height=0.,dx=0.,dy=0.;
    const double inverse=map_.inv_px_size;
    out.valid=bievr::sampleValueAndGradient(voxel,q.x()*inverse,q.y()*inverse,height,dx,dy);
    if(out.valid){
      const auto& R=voxel->T_C_W_.linear();
      out.normal=R.row(2).transpose();
      out.tangent=-inverse*(dx*R.row(0)+dy*R.row(1)).transpose();
      out.plane_residual=q.z();
      out.residual=q.z()-height;
    }
    return out;
  }

  std::vector<bool> informed(const Cloud& cloud,const Pose& p) const {
    bievr::Pointcloud source;
    source.resize(cloud.size());
    for(std::size_t i=0;i<cloud.size();++i)source[i]=cloud[i].getVector3fMap().cast<double>();
    const bievr::Transform pose(p.cast<double>());
    bievr::Pointcloud coarse,fine;
    bievr::sampleInformed(map_,pose,source,coarse,fine,map_.voxel_size,300);
    std::set<std::tuple<float,float,float>> lookup;
    for(std::size_t i=0;i<fine.size();++i)lookup.emplace(fine[i].x(),fine[i].y(),fine[i].z());
    std::vector<bool> selected(cloud.size(),false);
    for(std::size_t i=0;i<cloud.size();++i)selected[i]=lookup.count({cloud[i].x,cloud[i].y,cloud[i].z})>0;
    return selected;
  }
};

inline Eigen::Vector3d point(const Point& source,const Pose& pose){
  return (pose.topLeftCorner<3,3>()*source.getVector3fMap()+pose.topRightCorner<3,1>()).cast<double>();
}

inline m1::Vector row(const Point& source,const Pose& pose,const Eigen::Vector3d& derivative){
  const Eigen::Vector3d body=source.getVector3fMap().cast<double>();
  const Eigen::Vector3d t=pose.topLeftCorner<3,3>().cast<double>().transpose()*derivative;
  m1::Vector result;
  result<<t,body.cross(t)/5.;
  return result;
}

inline double huber(double value){
  const double abs=std::abs(value);
  return abs<=.1?.5*abs*abs:.1*(abs-.05);
}

struct Observation {
  fs::path out;
  tbb::global_control threads{tbb::global_control::max_allowed_parallelism,4};
  FrozenMap map;
  std::ofstream stats;
  const bool draw;
  Observation(const fs::path& folder,const std::string& asset,bool visualize)
    :out(folder),map(asset),stats(out/"m3.csv"),draw(visualize){
    stats<<"frame,stamp_ns,m2_state,directed,source,raw_source,candidates,base,micro,unknown,structure_queries,ndt_queries,geometry_ms,reward_ms,selection_ms,visual_ms,total_ms\n";
    std::ofstream(out/"m3r2_map_build.csv")<<"batches,points,voxels,ms\n"
      <<map.batches<<','<<map.points<<','<<map.voxels<<','<<map.build_ms<<'\n';
  }
  void before(int frame,unsigned long long stamp,const Pose& pose,const Cloud& source,const Cloud& raw,
              const m2::Result& weak){
    const auto start=Clock::now();
    const auto chosen=map.informed(source,pose);
    const auto phase=Clock::now();
    m3::Evaluation colors;
    colors.patches.resize(source.size());
    for(std::size_t i=0;i<source.size();++i){
      const auto support=map.at(point(source[i],pose));
      const int state=!support.valid?2:chosen[i]&&support.mid>0.?1:0;
      colors.patches[i]={support.mid,state};
      ++colors.classes[state];
    }
    const auto viz=Clock::now();
    if(draw)for(int kind=0;kind<3;++kind)
      m3::visual(out/(std::to_string(stamp)+"_m3_"+std::to_string(kind)+".xyz"),source,colors,kind);
    stats<<frame<<','<<stamp<<','<<m2::name(weak.state)<<','<<(weak.global.valid&&!weak.global.ambiguous)<<','
         <<source.size()<<','<<raw.size()<<",1,"<<colors.classes[0]<<','<<colors.classes[1]<<','<<colors.classes[2]<<','
         <<source.size()<<",0,"<<1000.*std::chrono::duration<double>(viz-phase).count()<<",0,"
         <<1000.*std::chrono::duration<double>(phase-start).count()<<','<<1000.*elapsed(viz)<<','
         <<1000.*elapsed(start)<<'\n'<<std::flush;
  }
};

inline int fixed(const fs::path& fixture,const fs::path& assets,const fs::path& out,double pixel){
  tbb::global_control threads(tbb::global_control::max_allowed_parallelism,4);
  fs::create_directories(out);
  std::ifstream input(fixture);
  std::ofstream scores(out/"scores.csv"),quality(out/"geometry.csv"),built(out/"maps.csv"),timings(out/"timing.csv"),viz(out/"point_view.csv");
  scores<<"case,pixel,arm,candidate,count,ndt_mean,ndt_support,image_support,common_support,common_huber,common_plane_huber\n";
  quality<<"case,pixel,arm,points,m2_dims,mid_positive,image_valid,weak_ndt,weak_plane,weak_image,weak_tangential,strong_ndt_fraction,strong_min_normalized\n";
  built<<"map,pixel,points,batches,voxels,milliseconds\n";
  timings<<"case,pixel,points,candidates,image_queries,query_ms,total_ms\n";
  viz<<"case,source_id,x,y,z,mid,valid,weak_plane,weak_image,group_repeat,absolute_group_gap\n";
  std::string name,map_name,mode,target_path,scan_path,patch_path,key,previous;
  float resolution;
  std::size_t count;
  std::unique_ptr<FrozenMap> texture,first,second;
  while(input>>name>>map_name>>resolution>>mode>>target_path>>scan_path>>patch_path>>count){
    std::vector<std::string> names;
    std::vector<Pose> bank;
    for(std::size_t i=0;i<count;++i){std::string label;input>>label;names.push_back(label);bank.push_back(readPose(input));}
    if(resolution!=1.f||((map_name!="annular15")&&(map_name!="TARGET")&&(map_name!="normal")&&(map_name!="legacy")))continue;
    key=name.rfind("ENWIDE",0)==0?"ENWIDE":name.rfind("H",0)==0?"HISTORY":name;
    if(previous!=key){
      previous=key;
      texture=std::make_unique<FrozenMap>(assets/(key+".bin"),pixel);
      built<<key<<','<<pixel<<','<<texture->points<<','<<texture->batches<<','<<texture->voxels<<','<<texture->build_ms<<'\n'<<std::flush;
      first.reset();second.reset();
      if(key=="ENWIDE"&&pixel==.05){
        first=std::make_unique<FrozenMap>(assets/"ENWIDE_A.bin");
        second=std::make_unique<FrozenMap>(assets/"ENWIDE_B.bin");
      }
    }
    const auto start=Clock::now();
    const auto raw=load(scan_path);
    const auto source=mode=="RAW"?downsample(raw):raw;
    m3::Map ndt(load(target_path),1.);
    const auto moments=ndt.moments(*source,bank.front());
    const auto complete=m2::summarize(moments);
    const auto weak=m2::evaluate(complete);
    if(names.front()=="seed_auto"){
      const auto probes=m3::localBank(bank.front(),weak);
      for(std::size_t i=1;i<probes.size();++i){names.push_back("probe"+std::to_string(i));bank.push_back(probes[i]);}
    }

    const auto query=Clock::now();
    std::vector<std::vector<Sample>> samples;
    std::vector<std::vector<m3::Response>> ndt_scores;
    std::vector<bool> common(source->size(),true);
    for(const auto& pose:bank){
      std::vector<Sample> here(source->size());
      for(std::size_t i=0;i<source->size();++i){
        here[i]=texture->at(point((*source)[i],pose));
        common[i]=common[i]&&here[i].valid;
      }
      samples.push_back(std::move(here));
      ndt_scores.push_back(ndt.response(*source,pose));
    }
    const double query_ms=1000.*elapsed(query);
    std::vector<double> mid(source->size(),0.),plane(mid),image(mid),tangent(mid);
    std::vector<m3::Patch> layout(source->size());
    const auto Pw=weak.global.projection;
    const m1::Matrix Ps=m1::Matrix::Identity()-Pw;
    for(std::size_t i=0;i<source->size();++i){
      const auto& s=samples.front()[i];
      const auto& p=(*source)[i];
      mid[i]=s.mid;
      if(!s.valid)continue;
      const auto jn=row(p,bank.front(),s.normal),jt=row(p,bank.front(),s.tangent);
      const double weight=std::abs(s.residual)>.1?.1/std::abs(s.residual):1.;
      plane[i]=weight*(Pw*jn).squaredNorm();
      image[i]=weight*(Pw*(jn+jt)).squaredNorm();
      tangent[i]=weight*(Pw*jt).squaredNorm();
      double gap=-1.;
      if(first){
        const auto world=point(p,bank.front());
        const auto a=first->at(world),b=second->at(world);
        if(a.valid&&b.valid) gap=std::abs(a.residual-(a.normal.dot(b.normal)>=0.?b.residual:-b.residual));
      }
      if((name=="ENWIDE244"||name=="FUSION1350")&&pixel==.05)
        viz<<name<<','<<i<<','<<p.x<<','<<p.y<<','<<p.z<<','<<s.mid<<','<<s.valid<<','<<plane[i]<<','<<image[i]<<','<<(gap>=0.)<<','<<gap<<'\n';
    }
    const std::size_t n=source->size()/2;
    std::vector<int> all(source->size());
    std::iota(all.begin(),all.end(),0);
    auto baseline=m1::voxelRepresentatives(*source,n);
    std::vector<int> exact;
    const auto informed=texture->informed(*source,bank.front());
    for(std::size_t i=0;i<informed.size();++i)if(informed[i])exact.push_back(i);
    const auto chosen_mid = m3::budget(mid,layout,*source,n,false);
    std::vector<std::pair<std::string,std::vector<int>>> arms{
      {"A_FULL",all},{"B_VOXEL",baseline},{"C_M1",m1::select(ndt,source,bank.front(),"M1",.50,729,false).retained},
      {"D_M3_R1",baseline},{"E_MID_EQUAL",chosen_mid},{"MID_DENSE_CLASS",exact}};
    const double denom=(complete.sum.cwiseProduct(Ps)).sum();
    const auto fStrong=(Ps*complete.sum*Ps).eval();
    Eigen::SelfAdjointEigenSolver<m1::Matrix> strongEig(fStrong);
    m1::Matrix whiten=m1::Matrix::Zero();
    int zero=0;
    for(int i=0;i<6;++i){
      const double lambda=strongEig.eigenvalues()[i];
      if(lambda>1e-7*strongEig.eigenvalues().maxCoeff())
        whiten.noalias()+=strongEig.eigenvectors().col(i)*strongEig.eigenvectors().col(i).transpose()/std::sqrt(lambda);
      else ++zero;
    }
    for(const auto& arm:arms){
      const auto& ids=arm.second;
      if(ids.empty())continue;
      const auto selected=m2::summarize(moments,&ids);
      Eigen::SelfAdjointEigenSolver<m1::Matrix> eig(whiten*(Ps*selected.sum*Ps)*whiten);
      double wplane=0.,wimage=0.,wtangent=0.;
      std::size_t positive=0,valid=0;
      for(int i:ids){positive+=(mid[i]>0.);valid+=samples.front()[i].valid;wplane+=plane[i];wimage+=image[i];wtangent+=tangent[i];}
      quality<<name<<','<<pixel<<','<<arm.first<<','<<ids.size()<<','<<(Pw.trace())<<','<<positive<<','<<valid<<','
             <<(selected.sum.cwiseProduct(Pw)).sum()<<','<<wplane<<','<<wimage<<','<<wtangent<<','
             <<(denom>0.?selected.sum.cwiseProduct(Ps).sum()/denom:0.)<<','
             <<(zero<6?eig.eigenvalues()[zero]*double(source->size())/ids.size():-1.)<<'\n';
      for(std::size_t j=0;j<bank.size();++j){
        std::size_t support=0,image_support=0,shared=0;
        double native=0.,residual=0.,rplane=0.;
        for(int i:ids){
          native+=ndt_scores[j][i].sum; support+=(ndt_scores[j][i].leaves>0); image_support+=samples[j][i].valid;
          if(common[i]){
            ++shared;
            residual+=huber(samples[j][i].residual);
            rplane+=huber(samples[j][i].plane_residual);
          }
        }
        scores.precision(12);
        scores<<name<<','<<pixel<<','<<arm.first<<','<<names[j]<<','<<ids.size()<<','<<native/ids.size()<<','
              <<support<<','<<image_support<<','<<shared<<','<<(shared?residual/shared:-1.)<<','
              <<(shared?rplane/shared:-1.)<<'\n';
      }
    }
    timings<<name<<','<<pixel<<','<<source->size()<<','<<bank.size()<<','<<source->size()*bank.size()<<','<<query_ms<<','<<1000.*elapsed(start)<<'\n'<<std::flush;
  }
  return 0;
}
} // namespace m3r2
