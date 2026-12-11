#pragma once
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <unordered_map>
#include <vector>
#include <Eigen/Eigenvalues>
#include <bievr_lio/bievr_map.h>

namespace cdma {

using Clock=std::chrono::steady_clock;

struct Attribute {
  uint64_t key=0;
  std::array<float,6> elements{};
  uint32_t scans=0;
  uint16_t pixels=0;
  uint16_t valid=0;

  Eigen::Matrix3d matrix() const {
    const auto& q=elements;
    Eigen::Matrix3d b;
    b<<q[0],q[1],q[2],q[1],q[3],q[4],q[2],q[4],q[5];
    return b;
  }

  double score(const Eigen::Vector3d& d) const {
    const auto& q=elements;
    const double x=d.x(),y=d.y(),z=d.z();
    return std::max(0.,q[0]*x*x+q[3]*y*y+q[5]*z*z+
        2.*(q[1]*x*y+q[2]*x*z+q[4]*y*z));
  }
};
static_assert(sizeof(Attribute)==40);

template<class T> void readExact(std::istream& input,T* value,size_t count=1){
  if(!input.read(reinterpret_cast<char*>(value),sizeof(T)*count))
    throw std::runtime_error("Truncated CDMA input");
}

class Table {
 public:
  explicit Table(const std::string& path) {
    std::ifstream file(path,std::ios::binary);
    uint64_t size;
    readExact(file,&size);
    if(size>10000000) throw std::runtime_error("Invalid table length");
    rows.resize(size);
    readExact(file,rows.data(),size);
    for(size_t i=1;i<rows.size();++i)
      if(rows[i-1].key>=rows[i].key) throw std::runtime_error("Unsorted CDMA records");
    if(file.peek()!=EOF) throw std::runtime_error("Trailing CDMA bytes");
  }

  const Attribute* find(size_t key) const {
    const auto it=std::lower_bound(rows.begin(),rows.end(),key,
        [](const Attribute& a,uint64_t b){return a.key<b;});
    return it!=rows.end()&&it->key==key&&it->valid?&*it:nullptr;
  }
  size_t bytes() const { return rows.size()*sizeof(Attribute)+sizeof(uint64_t); }
 private:
  std::vector<Attribute> rows;
};

struct Height {
  double sum=0,weight=0;
  uint32_t frames=0,last=0;
  void add(uint32_t frame,double w,double z){
    sum+=w*z;
    weight+=w;
    if(last!=frame){++frames;last=frame;}
  }
  bool supported() const { return frames>=2; }
  double value() const { return sum/weight; }
};

struct Chart {
  const bievr::Voxel* voxel=nullptr;
  int rows=0,cols=0;
  std::vector<std::array<Height,2>> pixels;
  uint32_t frames[2]{},last[2]{};

  const Height& at(int x,int y,int group) const {return pixels[size_t(y)*cols+x][group];}

  bool gradient(int x,int y,int group,double inv_size,Eigen::Vector3d& out) const {
    const auto& center=at(x,y,group);
    const auto& l=at(x-1,y,group);
    const auto& r=at(x+1,y,group);
    const auto& b=at(x,y-1,group);
    const auto& t=at(x,y+1,group);
    if(!center.supported()||!l.supported()||!r.supported()||!b.supported()||!t.supported()) return false;
    const Eigen::Vector3d local(-.5*inv_size*(r.value()-l.value()),-.5*inv_size*(t.value()-b.value()),0.);
    out=voxel->T_C_W_.linear().transpose()*local;
    return true;
  }
};

struct MathAudit {
  double quantization=0,negative_eigenvalue=0,rotation=0,sign=0;
  size_t tested=0;
  void check(const Attribute& row,const Eigen::Matrix3d& exact) {
    const Eigen::Matrix3d rounded=row.matrix();
    const double scale=std::max(1.,exact.norm());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(rounded,Eigen::EigenvaluesOnly);
    if(eigen.info()!=Eigen::Success) throw std::runtime_error("Invalid CDMA eigensystem");
    negative_eigenvalue=std::max(negative_eigenvalue,-eigen.eigenvalues().minCoeff()/scale);
    // Frobenius error bounds the absolute quadratic error for every unit direction.
    quantization=std::max(quantization,(rounded-exact).norm()/scale);
    const Eigen::Matrix3d q=Eigen::AngleAxisd(.47,Eigen::Vector3d(1.,2.,3.).normalized()).toRotationMatrix();
    for(const Eigen::Vector3d& d:{Eigen::Vector3d::UnitX().eval(),Eigen::Vector3d(1.,-2.,4.).normalized()}){
      const auto u=(q*d).eval();
      rotation=std::max(rotation,std::abs(d.dot(exact*d)-u.dot(q*exact*q.transpose()*u))/scale);
      sign=std::max(sign,std::abs(row.score(d)-row.score(-d))/scale);
    }
    ++tested;
  }
};

class Builder {
 public:
  explicit Builder(const bievr::BIEVRMap& map):map_(map){}

  void frame(uint32_t index,int group,const bievr::Transform& pose,const std::vector<std::array<double,4>>& returns){
    ++frames_[group];
    input_[group]+=returns.size();
    for(const auto& p:returns){
      const Eigen::Vector3d q(p[0],p[1],p[2]);
      if(!q.allFinite()||!std::isfinite(p[3])||p[3]<=0) continue;
      const auto w=pose*q;
      const auto key=map_.hashIndex(w);
      const auto* voxel=map_.getVoxel(key);
      if(!voxel||!voxel->observed_) continue;
      const Eigen::Vector3d local=voxel->T_C_W_*w;
      const int x=std::floor(local.x()*map_.inv_px_size),y=std::floor(local.y()*map_.inv_px_size);
      const int rows=voxel->bump_weights_.rows(),cols=voxel->bump_weights_.cols();
      if(x<0||x>=cols||y<0||y>=rows) continue;
      auto& chart=charts_[key];
      if(!chart.voxel){
        chart.voxel=voxel;
        chart.rows=rows;
        chart.cols=cols;
        chart.pixels.resize(size_t(rows)*cols);
      }
      if(chart.last[group]!=index){++chart.frames[group];chart.last[group]=index;}
      chart.pixels[size_t(y)*cols+x][group].add(index,std::min(.5,1./p[3]),local.z());
      ++assigned_[group];
    }
  }

  void write(const std::string& out) const {
    std::array<std::vector<Attribute>,2> tables;
    std::array<MathAudit,2> math;
    std::array<size_t,2> valid_charts{};
    size_t both=0, common_px=0;
    std::ofstream structure(out+"/chart_support.csv");
    structure<<"key,mid,cx,cy,cz,A_scans,B_scans,A_pixels,B_pixels,common_pixels\n";
    structure<<std::setprecision(12);
    for(const auto& [key,chart]:charts_){
      Eigen::Matrix3d sum[2]={Eigen::Matrix3d::Zero(),Eigen::Matrix3d::Zero()};
      int count[2]{},common=0;
      for(int y=1;y+1<chart.rows;++y) for(int x=1;x+1<chart.cols;++x){
        bool legal[2];
        for(int g=0;g<2;++g){
          Eigen::Vector3d gradient;
          legal[g]=chart.gradient(x,y,g,map_.inv_px_size,gradient);
          if(legal[g]){sum[g].noalias()+=gradient*gradient.transpose();++count[g];}
        }
        common+=legal[0]&&legal[1];
      }
      for(int g=0;g<2;++g){
        Attribute row;
        row.key=key;
        row.scans=chart.frames[g];
        row.pixels=std::min(count[g],65535);
        row.valid=count[g]>=5;
        if(row.valid){
          const Eigen::Matrix3d matrix=sum[g]/count[g];
          row.elements={float(matrix(0,0)),float(matrix(0,1)),float(matrix(0,2)),
                        float(matrix(1,1)),float(matrix(1,2)),float(matrix(2,2))};
          math[g].check(row,matrix);
          ++valid_charts[g];
        }
        tables[g].push_back(row);
      }
      both+=(count[0]>=5&&count[1]>=5);
      common_px+=common;
      const auto p=(chart.voxel->sum_/chart.voxel->num_points_).eval();
      structure<<key<<','<<chart.voxel->mean_img_dist_<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','
          <<chart.frames[0]<<','<<chart.frames[1]<<','<<count[0]<<','<<count[1]<<','<<common<<'\n';
    }
    std::ofstream audit(out+"/build_audit.csv");
    audit<<"group,frames,input_returns,assigned_returns,frozen_voxels,touched_charts,valid_charts,both_valid,common_px,bytes,negative_eigenvalue,quantization_bound,rotation_error,sign_error\n";
    audit<<std::setprecision(16);
    for(int g=0;g<2;++g){
      auto& rows=tables[g];
      std::sort(rows.begin(),rows.end(),[](const auto& a,const auto& b){return a.key<b.key;});
      const char name=g?'B':'A';
      const uint64_t n=rows.size();
      std::ofstream bin(out+"/attr_"+name+".bin",std::ios::binary);
      bin.write(reinterpret_cast<const char*>(&n),sizeof(n));
      bin.write(reinterpret_cast<const char*>(rows.data()),rows.size()*sizeof(Attribute));
      if(!bin||!audit||!structure) throw std::runtime_error("Could not archive CDMA map attributes");
      audit<<name<<','<<frames_[g]<<','<<input_[g]<<','<<assigned_[g]<<','<<map_.size()<<','<<n<<','
          <<valid_charts[g]<<','<<both<<','<<common_px<<','<<n*sizeof(Attribute)+sizeof(n)<<','
          <<math[g].negative_eigenvalue<<','<<math[g].quantization<<','<<math[g].rotation<<','<<math[g].sign<<'\n';
      if(!math[g].tested||math[g].negative_eigenvalue>5e-7||math[g].quantization>5e-7||
         math[g].rotation>1e-12||math[g].sign>1e-12) throw std::runtime_error("CDMA numerical acceptance failed");
    }
  }
 private:
  const bievr::BIEVRMap& map_;
  std::unordered_map<size_t,Chart> charts_;
  uint64_t frames_[2]{},input_[2]{},assigned_[2]{};
};

inline void build(const bievr::BIEVRMap& map,const char* capture,const std::string& out,bool shield){
  std::ifstream input(capture,std::ios::binary);
  if(!input) throw std::runtime_error("Missing mapping-only capture");
  Builder builder(map);
  uint32_t index=0;
  uint64_t previous=0;
  while(input.peek()!=EOF){
    ++index;
    uint64_t stamp=0;
    uint32_t count,stage=0;
    Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();
    if(shield){
      readExact(input,&stamp);
      readExact(input,&stage);
      if(stage||stamp>=1706671529700000000ULL||stamp<=previous)
        throw std::runtime_error("Invalid mapping/test boundary");
      previous=stamp;
    }
    readExact(input,&count);
    if(shield) readExact(input,pose.data(),16);
    if(count>300000) throw std::runtime_error("Invalid capture size");
    std::vector<std::array<double,4>> cloud(count);
    readExact(input,cloud.data(),count);
    builder.frame(index,shield?(stamp/1000000000ULL)%2:(index-1)%2,bievr::Transform(pose),cloud);
  }
  if(index!=(shield?2400u:1513u)) throw std::runtime_error("Incomplete mapping capture");
  builder.write(out);
}

}  // namespace cdma
