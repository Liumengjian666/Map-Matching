#include <fstream>
#include <iomanip>
#include "recovery.hpp"

using namespace t3;
inline void pose_line(std::ostream& f,const V6& x){
 for(int k=0;k<6;++k)f<<','<<x[k];
}
int main(int argc,char** argv){
 if(argc!=10)throw std::runtime_error("NDT scan 3.5cm 10cm raw context prefix frame historical_offset");
 const std::string prefix=argv[7],frame=argv[8];
 const double historic=std::stod(argv[9]);
 auto file=[&](const std::string& name,const std::string& headers){
   std::ofstream f(prefix+name+".csv");
   f<<headers<<'\n'<<std::setprecision(10);
   return f;
 };
 Cloud::Ptr all(new Cloud),target(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*target)<0||pcl::io::loadPCDFile(argv[2],*all)<0)return 2;
 std::ifstream ctx(argv[6]);V6 x;Eigen::Vector3d axis;double r0,sigma,t;
 for(int i=0;i<6;++i)ctx>>x[i];
 for(int i=0;i<3;++i)ctx>>axis[i];
 ctx>>r0>>sigma>>t;
 if(!ctx||axis.norm()<.9)throw std::runtime_error("bad context row");
 axis.normalize();const V6 w=weak(axis);const L5 S=strong(axis);
 Native solver(target);
 const auto full=voxel(all,.10);
 const auto source=t4::coarse_pool(full,solver,x,S,w,'S',45101);
 solver.setInputSource(source);
 std::array<t5::Bank,4> banks;
 std::array<std::vector<t4::Candidate>,4> modes;
 for(int i=0;i<4;++i){
   banks[i]=t5::search(solver,x,S,w,r0,sigma,i);
   modes[i]=t5::peaks(solver,x,S,w,banks[i]);
 }
 const bool natural=modes[1].size()>1;
 const auto base=modes[1][0];
 double alt_u=std::abs(historic)>.2?historic:(natural?modes[1][1].u:1.9);
 V6 alt_center=x+alt_u*w;
 const auto p=solver.profile(alt_center,S);
 V6 alt=alt_center+S*p.delta;
 const std::string provenance=std::abs(historic)>.2?"HISTORICAL_PEAK":(natural?"DETECTED_NATIVE_COMPETITOR":"CONTROLLED_OFFSET");
 auto coverage=file("coverage","frame,policy,target_kind,check_u_m,search_radius_m,sigma_m,slots,modes,covered,nearest_slot_m,nearest_mode_m,boundary_outward,extended,aggregate_profile_s,failure");
 auto bank_file=file("bank","frame,policy,kind,u_m,cost,kkt,x,y,z,rx,ry,rz");
 for(int i=0;i<4;++i){
   const auto& bank=banks[i];
   const auto& group=modes[i];
   auto nearest=[](const auto& v,double u){
     double best=1e6;
     for(const auto& q:v)best=std::min(best,std::abs(u-q.u));
     return best;
   };
   const double slot=nearest(bank.slots,alt_u), mode=nearest(group,alt_u);
   const bool covered=std::abs(alt_u)<=bank.radius+1e-10;
   const auto outcome=!covered?"RANGE_LIMIT":(mode<=.15?"NEAR_PEAK":(slot>.12?"GRID_SPACING":"NO_NEAR_ELIGIBLE_PEAK"));
   coverage<<frame<<",H"<<i<<','<<provenance<<','<<alt_u<<','<<bank.radius<<','<<bank.sigma<<','<<bank.slots.size()<<','<<group.size()<<','
     <<covered<<','<<slot<<','<<mode<<','<<bank.outward<<','<<bank.extended<<','<<bank.t0<<','<<outcome<<'\n';
   for(const auto* q:{&bank.slots,&group})for(const auto& v:*q){
     bank_file<<frame<<",H"<<i<<','<<(q==&bank.slots?"SLOT":"PEAK")<<','<<v.u<<','<<v.cost<<','<<v.kkt;
     pose_line(bank_file,v.x);bank_file<<'\n';
   }
 }
 auto dense=file("dense","frame,points,protocol,u_m,delta_u_m,actual_cost,base_cost,relative_reward,kkt,native_eligible");
 for(const auto& pool:{source,full}){
   solver.setInputSource(pool);
   const auto base_fit=solver.profile(x,S);
   for(double delta:{-.20,-.15,-.10,-.05,0.,.05,.10,.15,.20}){
     const double u=alt_u+delta;
     const auto f=solver.profile(x+u*w,S);
     dense<<frame<<','<<pool->size()<<','<<(pool==full?"FULL":"SPACE25")<<','<<u<<','<<delta<<','<<f.e.cost<<','<<base_fit.e.cost<<','
        <<f.e.cost/base_fit.e.cost<<','<<f.kkt<<','<<(f.e.cost<=.90*base_fit.e.cost)<<'\n';
   }
 }
 solver.setInputSource(source);
 const auto rays=t5::rays(*all,.10);
 auto validation=file("validation","frame,map,source_rays,valid_a,valid_b,multi_a,multi_b,occlusion_a,occlusion_b,common,predict_s,mean_roughness_a_m,mean_range_gap_m,margin_positive");
 auto multi=file("multires","frame,map,geometry_pool,common,blocks,loss_a,loss_b,positive,decisive,finite_recovery_a_mm,finite_recovery_b_mm");
 auto selection=file("selection","frame,map,method,seed,legal_common,count,blocks,physical,positive,ea,eb,score_delta,physical_delta,max_structure_share,without_dominant,decisive,kind");
 auto support=file("support","frame,map,id,range_m,gap_m,epsilon_m,margin_m2,chosen,a_x,a_y,a_z,b_x,b_y,b_z,a_error_m,b_error_m,rough_a,rough_b");
 const std::array<std::string,4> labels{"NDT_TARGET_POINT_SUPPORT","10CM","35MM","RAW"};
 const std::array<double,4> leaves{.15,.10,.035,.018};
 const double fixed_radius=std::getenv("T5_MATCHED_RADIUS")?.24:0.;
 std::array<std::vector<t5::Prediction>,4> A,B;
 std::vector<unsigned char> common(rays.size(),1);
 std::array<std::array<std::vector<t5::Prediction>,2>,4> local;
 std::array<std::vector<unsigned char>,2> local_common{std::vector<unsigned char>(rays.size(),1),std::vector<unsigned char>(rays.size(),1)};
 for(unsigned j=0;j<4;++j){
   const int paths[]={1,4,3,5};
   const auto begin=Time::now();
   t5::SurfaceIndex surface(argv[paths[j]],leaves[j],fixed_radius);
   A[j]=surface.predict(rays,solver.transform(base.x));
   B[j]=surface.predict(rays,solver.transform(alt));
   const double time=seconds(begin);
   unsigned va=0,vb=0,ma=0,mb=0,oa=0,ob=0,count=0,positive=0;
   double rough=0,gaps=0;
   for(std::size_t i=0;i<rays.size();++i){
     const auto& a=A[j][i];const auto& b=B[j][i];
     va+=a.valid();vb+=b.valid();ma+=a.status==2;mb+=b.status==2;oa+=a.status==5;ob+=b.status==5;
     if(a.valid())rough+=a.rough;
     common[i]=common[i]&&a.valid()&&b.valid();
     if(a.valid()&&b.valid()){
       const double gap=std::abs(b.depth-a.depth);
       gaps+=gap;++count;positive+=gap>2*(.015+2*std::max(a.rough/a.incidence,b.rough/b.incidence));
     }
   }
   validation<<frame<<','<<labels[j]<<','<<rays.size()<<','<<va<<','<<vb<<','<<ma<<','<<mb<<','<<oa<<','<<ob<<','
             <<count<<','<<time<<','<<rough/std::max(1u,va)<<','<<gaps/std::max(1u,count)<<','<<positive<<'\n';
   for(unsigned k=0;k<2;++k){
     const double u=k==0?-.10:.10;
     local[j][k]=surface.predict(rays,solver.transform(base.x+u*w));
     for(std::size_t i=0;i<rays.size();++i)local_common[k][i]=local_common[k][i]&&local[j][k][i].valid();
   }
 }
 auto recover=[&](unsigned j,unsigned k,bool identical_pool){
   const double u=k==0?-.10:.10;
   const auto R=solver.transform(base.x+u*w).topLeftCorner<3,3>().cast<double>().eval();
   std::vector<t4::Sample> data;
   for(std::size_t i=0;i<rays.size();++i){
     const auto& v=local[j][k][i];
     if(!v.valid()||(identical_pool&&!local_common[k][i]))continue;
     data.push_back({int(i),v.error,v.n.dot(axis)/v.n.dot(R*rays[i].unit),1.});
   }
   return 1000*std::abs(u+t4::exact(data,-.12,.12));
 };
 for(unsigned j=0;j<4;++j){
   for(auto* mask:{static_cast<const std::vector<unsigned char>*>(nullptr),static_cast<const std::vector<unsigned char>*>(&common)}){
     const auto r=t5::score(rays,A[j],B[j],*all,axis,0,45101,mask);
     multi<<frame<<','<<labels[j]<<','<<(mask?"ALL_RESOLUTION_INTERSECTION":"NATIVE_COMMON")<<','<<r.common<<','<<r.blocks<<','
       <<r.ea<<','<<r.eb<<','<<r.positive<<','<<r.better()<<','<<recover(j,0,mask!=nullptr)<<','<<recover(j,1,mask!=nullptr)<<'\n';
   }
   if(j<2)continue;
   for(int k=0;k<6;++k)for(unsigned seed:{45101u,45102u,45103u}){
     if(k!=2&&seed!=45101)continue;
     const auto r=t5::score(rays,A[j],B[j],*all,axis,k,seed);
     selection<<frame<<','<<labels[j]<<",F"<<k<<','<<seed<<','<<r.common<<','<<r.count<<','<<r.blocks<<','<<r.physical<<','
        <<r.positive<<','<<r.ea<<','<<r.eb<<','<<r.eb-r.ea<<','<<r.physical_delta<<','<<r.max_share<<','<<r.without_best<<','<<r.better()<<','<<provenance<<'\n';
     if(k==5&&j==2){
       std::vector<unsigned char> kept(rays.size());
       for(auto q:r.selected)kept[q.id]=1;
       for(std::size_t i=0;i<rays.size();++i){
         const auto& a=A[j][i];const auto& b=B[j][i];
         if(!a.valid()||!b.valid())continue;
         const double gap=b.depth-a.depth,eps=.015+2*std::max(a.rough/a.incidence,b.rough/b.incidence);
         support<<frame<<','<<labels[j]<<','<<rays[i].id<<','<<rays[i].range<<','<<gap<<','<<eps<<','
           <<std::max(0.,gap*gap-2*eps*std::abs(gap))<<','<<int(kept[i]);
         for(const auto& q:{a.p,b.p})support<<','<<q.x()<<','<<q.y()<<','<<q.z();
         support<<','<<a.error<<','<<b.error<<','<<a.rough<<','<<b.rough<<'\n';
       }
     }
   }
 }
}
