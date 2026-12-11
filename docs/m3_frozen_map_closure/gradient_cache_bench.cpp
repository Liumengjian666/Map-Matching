#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <sstream>
#include <unordered_map>
#include <vector>
#include "bievr_lio/ls_optimizer.h"

using Clock=std::chrono::steady_clock;

template<class T> void read(std::istream& input,T* values,size_t count=1){
  if(!input.read(reinterpret_cast<char*>(values),sizeof(T)*count)) throw std::runtime_error("Truncated raster");
}

struct Chart {
  bievr::Voxel voxel;
  Eigen::MatrixXd du,dv;
  Eigen::Matrix<uint8_t,Eigen::Dynamic,Eigen::Dynamic> valid;

  void prepare(){
    const auto& image=voxel.bump_smoothed_;
    const auto& weight=voxel.bump_weights_;
    du=Eigen::MatrixXd::Zero(image.rows(),image.cols());
    dv=du;
    valid.resize(image.rows(),image.cols());
    valid.setZero();
    for(int y=1;y+1<image.rows();++y) for(int x=1;x+1<image.cols();++x){
      if(weight(y,x)>0 && weight(y,x-1)>0 && weight(y,x+1)>0 && weight(y-1,x)>0 && weight(y+1,x)>0){
        du(y,x)=.5*(double(image(y,x+1))-double(image(y,x-1)));
        dv(y,x)=.5*(double(image(y+1,x))-double(image(y-1,x)));
        valid(y,x)=1;
      }
    }
  }

  bool sample(double u,double v,double& h,double& a,double& b,bool& hit) const {
    const int x=std::floor(u),y=std::floor(v);
    hit=x>=1 && y>=1 && x+2<valid.cols() && y+2<valid.rows() &&
        valid(y,x) && valid(y,x+1) && valid(y+1,x) && valid(y+1,x+1);
    if(!hit) return bievr::sampleValueAndGradient(&voxel,u,v,h,a,b);
    const double dx=u-x,dy=v-y;
    const auto blend=[&](const auto& m){
      return (1-dy)*((1-dx)*m(y,x)+dx*m(y,x+1))+dy*((1-dx)*m(y+1,x)+dx*m(y+1,x+1));
    };
    h=blend(voxel.bump_smoothed_);
    a=blend(du);
    b=blend(dv);
    return true;
  }
};

struct Query {const Chart* chart;double u,v;};

int main(int argc,char** argv){
  if(argc!=4) throw std::runtime_error("raster point_details.csv output.csv");
  std::ifstream raster(argv[1],std::ios::binary);
  if(!raster) throw std::runtime_error("Cannot open raster");
  std::unordered_map<size_t,Chart> charts;
  while(raster.peek()!=EOF){
    size_t key;
    int dims[2];
    double pose[16],mid;
    read(raster,&key);read(raster,pose,16);read(raster,dims,2);read(raster,&mid);
    auto& v=charts[key].voxel;
    for(auto* image:{&v.bump_img_,&v.bump_smoothed_,&v.bump_weights_}){
      image->resize(dims[0],dims[1]);
      read(raster,image->data(),image->size());
    }
  }
  size_t pixels=0;
  const auto start=Clock::now();
  for(auto& [key,chart]:charts){
    chart.prepare();
    pixels+=chart.du.size();
  }
  const double prepare_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  std::ifstream samples(argv[2]);
  std::string line;
  std::getline(samples,line);
  std::vector<Query> queries;
  while(std::getline(samples,line)){
    std::istringstream row(line);
    std::string value;
    size_t key=0;
    double u=0,v=0;
    for(int k=0;k<=8;++k){
      std::getline(row,value,',');
      if(k==3) key=std::stoull(value);
      if(k==7) u=std::stod(value);
      if(k==8) v=std::stod(value);
    }
    queries.push_back({&charts.at(key),u,v});
  }
  size_t hits=0,mismatched=0;
  double largest=0;
  for(const auto& q:queries){
    double h0=0,du0=0,dv0=0,h1=0,du1=0,dv1=0;
    bool hit=false;
    const auto a=bievr::sampleValueAndGradient(&q.chart->voxel,q.u,q.v,h0,du0,dv0);
    const auto b=q.chart->sample(q.u,q.v,h1,du1,dv1,hit);
    mismatched+=a!=b;
    hits+=hit;
    largest=std::max({largest,std::abs(h0-h1),std::abs(du0-du1),std::abs(dv0-dv1)});
  }
  std::ofstream output(argv[3]);
  output<<std::setprecision(12)<<"pass,queries,cache_hits,mask_mismatches,max_abs_difference_m_per_pixel_or_m,charts,pixels,extra_dense_bytes,build_ms,author_ms,cache_ms\n";
  const auto runtime=[&](bool cache){
    double checksum=0;
    const auto loop=Clock::now();
    for(int iteration=0;iteration<16;++iteration) for(const auto& q:queries){
      double h=0,du=0,dv=0;
      bool hit=false;
      const bool ok=cache?q.chart->sample(q.u,q.v,h,du,dv,hit)
          :bievr::sampleValueAndGradient(&q.chart->voxel,q.u,q.v,h,du,dv);
      if(ok) checksum+=h+du+dv;
    }
    const double ms=std::chrono::duration<double,std::milli>(Clock::now()-loop).count();
    if(!std::isfinite(checksum)) throw std::runtime_error("Nonfinite sampled height");
    return ms/16.;
  };
  for(int pass=0;pass<7;++pass){
    double a,b;
    if(pass%2){b=runtime(true);a=runtime(false);}
    else{a=runtime(false);b=runtime(true);}
    output<<pass<<','<<queries.size()<<','<<hits<<','<<mismatched<<','<<largest<<','<<charts.size()<<','<<pixels<<','
          <<pixels*17<<','<<prepare_ms<<','<<a<<','<<b<<'\n';
  }
}
