#include <fstream>
#include <iomanip>
#include <iostream>
#include "bias_fine.hpp"

using namespace t3;
template<typename T> void csv(std::ostream& f,const T& x){
 for(int i=0;i<x.rows();++i)for(int j=0;j<x.cols();++j)f<<','<<x(i,j);
}
int main(int argc,char** argv){
 if(argc!=7)throw std::runtime_error("map scan fine context.txt output frame");
 const std::string prefix=argv[5],frame=argv[6];
 auto file=[&](const std::string& name,const std::string& header){
   std::ofstream f(prefix+name+".csv");f<<header<<'\n'<<std::setprecision(10);return f;
 };
 Cloud::Ptr raw(new Cloud),target(new Cloud);
 if(pcl::io::loadPCDFile(argv[1],*target)<0||pcl::io::loadPCDFile(argv[2],*raw)<0)return 2;
 Native solver(target);
 FineMap map(argv[3]);
 std::vector<int> raw_ids;
 auto fine=t4::fine_source(*raw,&raw_ids),full=voxel(raw,.10),ordinary=voxel(raw,.20);
 std::ifstream ctx(argv[4]);
 V6 x;Eigen::Vector3d axis;
 for(int i=0;i<6;++i)ctx>>x[i];
 for(int i=0;i<3;++i)ctx>>axis[i];
 if(!ctx||axis.norm()<.9)throw std::runtime_error("invalid chart");
 axis.normalize();
 const auto S=strong(axis);const auto w=weak(axis);
 auto coarse=file("coarse","frame,method,seed,retained,selection_s,optimize_s,score_calls,kkt,strong_m,rotation_deg");
 solver.setInputSource(full);
 auto profile=solver.profile(x,S);
 const V6 anchor=x+S*profile.delta;
 for(char control:std::string("UVSR"))for(unsigned seed:{45101u,45102u,45103u}){
   if(control!='S'&&seed!=45101)continue;
   auto t=Time::now();
   auto pool=t4::coarse_pool(full,solver,x,S,w,control,seed);
   const auto selection=seconds(t);
   t=Time::now();solver.setInputSource(pool);const auto fit=solver.profile(x,S);
   const V6 delta=S*(fit.delta-profile.delta);
   coarse<<frame<<','<<control<<','<<seed<<','<<pool->size()<<','<<selection<<','<<seconds(t)<<','<<fit.calls<<','<<fit.kkt
         <<','<<delta.head<3>().norm()<<','<<delta.tail<3>().norm()*180./std::acos(-1.)<<'\n';
 }
 solver.setInputSource(ordinary);
 const V6 c1=x+S*solver.profile(x,S).delta;
 auto local=file("local","frame,perturb_m,level,selection,seed,retained,gradient,curvature,requery_gradient,requery_curvature,active_before,active_after,changed,retention,queries,before,after,accepted,shift_m,signed_anchor_error_m,total_s");
 auto guard=file("guard","frame,perturb_m,level,selection,seed,strong_m,rotation_deg,same_u_score_delta,strong_pass");
 auto viz=file("viz","frame,perturb_m,id,chosen,detail,source_x,source_y,source_z,map_x,map_y,map_z,residual,a,block_g");
 auto path=file("path","frame,perturb_m,mode,weak_error_m,delta_strong_m,rotation_deg,common,loss_delta_vs_seed");
 auto blocks=file("blocks","frame,perturb_m,level,selection,seed,block_x,block_y,block_z,weight,gradient,curvature,hits");
 for(double perturb:{-.10,.10}){
   const V6 seed_pose=c1+perturb*w;
   for(int level:{0,1,2,3,4})for(int method=0;method<8;++method){
     if(level<4&&method!=0)continue;
     for(unsigned seed:{45101u,45102u,45103u}){
       if(method!=2&&seed!=45101)continue;
       auto t=Time::now();
       const auto z=t4::refine(map,solver,*fine,seed_pose,axis,level,method,seed);
       local<<frame<<','<<perturb<<','<<level<<','<<method<<','<<seed<<','<<z.hits<<','<<z.g<<','<<z.H<<','<<z.second_g<<','<<z.second_H
            <<','<<z.active_before<<','<<z.active_after<<','<<z.changed<<','<<z.retention<<','<<z.queries<<','<<z.before<<','<<z.after<<','<<z.pass
            <<','<<w.dot(z.out-seed_pose)<<','<<w.dot(z.out-c1)<<','<<seconds(t)<<'\n';
       std::map<t4::Cell,std::array<double,4>> g;
       for(const auto& h:z.selected)if(std::abs(h.r)<.1){
         auto& v=g[t4::cell(*fine,h.id,.24)];
         v[0]+=h.w;v[1]+=h.w*h.a*h.r;v[2]+=h.w*h.a*h.a;v[3]++;
       }
       for(const auto& b:g)blocks<<frame<<','<<perturb<<','<<level<<','<<method<<','<<seed<<','<<b.first[0]<<','<<b.first[1]<<','<<b.first[2]
         <<','<<b.second[0]<<','<<b.second[1]<<','<<b.second[2]<<','<<b.second[3]<<'\n';
       solver.setInputSource(full);
       const V6 center=x+w*w.dot(z.out-x);
       const auto p=solver.profile(center,S);
       const V6 gap=z.out-center-S*p.delta;
       const auto m=gap.head<3>().norm(),deg=gap.tail<3>().norm()*180./std::acos(-1.);
       const auto cost=solver.evaluate(z.out,false).cost-p.e.cost;
       guard<<frame<<','<<perturb<<','<<level<<','<<method<<','<<seed<<','<<m<<','<<deg<<','<<cost<<','<<(m<=.02&&deg<=.2&&cost<=.002)<<'\n';
       if(level==2&&method==0){
         for(const auto& item:std::array<std::pair<std::string,V6>,2>{{{"fixed",z.out},{"conditional",center+S*p.delta}}}){
           const V6 delta=item.second-seed_pose;
           const auto check=t4::compare(map,solver,*fine,seed_pose,item.second);
           path<<frame<<','<<perturb<<','<<item.first<<','<<w.dot(item.second-c1)<<','<<(delta.head<3>()-axis*w.dot(delta)).norm()<<','
               <<delta.tail<3>().norm()*180./std::acos(-1.)<<','<<check.common<<','<<check.all<<'\n';
         }
       }
       if(level==4&&method==6&&frame=="1350"){
         std::vector<double> selected(fine->size(),0);
         for(const auto& h:z.selected)selected[h.id]=h.w;
         for(const auto& h:z.original)if(h.detail||std::abs(h.n.dot(axis))>.2){
           const auto tf=solver.transform(seed_pose);
           viz<<frame<<','<<perturb<<','<<raw_ids[h.id]<<','<<(selected[h.id]>0)<<','<<h.detail;
           const Eigen::Vector3f world=tf.block<3,3>(0,0)*(*fine)[h.id].getVector3fMap()+tf.block<3,1>(0,3);
           csv(viz,world);csv(viz,h.q);
           viz<<','<<h.r<<','<<h.n.dot(axis)<<','<<selected[h.id]*h.n.dot(axis)*h.r<<'\n';
         }
       }
     }
   }
 }
 auto bank=file("bank","frame,slot,u_m,cost,kkt,is_mode,is_boundary,x,y,z,rx,ry,rz");
 auto cross=file("cross","frame,slot,u_m,common,detail,blocks,diff_blocks,selected,full_loss_delta,detail_loss_delta,reliable_loss_delta,reliable_base,median_detail_offset_m");
 solver.setInputSource(full);
 const auto grid=t4::bank(solver,x,S,w,2.,.10);
 const auto modes=t4::modes(grid);
 auto mode_geometry=file("mode_viz","frame,slot,id,detail_a,detail_b,selected,qax,qay,qaz,qbx,qby,qbz,scan_a_x,scan_a_y,scan_a_z,scan_b_x,scan_b_y,scan_b_z,res_a,res_b,delta_surface_m");
 for(std::size_t i=0;i<grid.size();++i){
   const auto& k=grid[i];
   const bool mode=std::find(modes.begin(),modes.end(),i)!=modes.end();
   bank<<frame<<','<<i<<','<<k.u<<','<<k.cost<<','<<k.kkt<<','<<mode<<','<<(i==0||i==grid.size()-1);
   csv(bank,k.x);bank<<'\n';
   if(!mode||i==grid.size()/2)continue;
   const auto c=t4::compare(map,solver,*fine,anchor,k.x);
   cross<<frame<<','<<i<<','<<k.u<<','<<c.common<<','<<c.detail<<','<<c.blocks<<','<<c.diff_blocks<<','<<c.compared<<','
        <<c.all<<','<<c.fine<<','<<c.reliable<<','<<c.reliable_base<<','<<c.median_diff<<'\n';
   if(frame=="1350"||frame=="1740"||frame=="3720"){
     const auto ta=solver.transform(anchor),tb=solver.transform(k.x);
     const auto A=map.pairs(*fine,ta),B=map.pairs(*fine,tb);
     const auto hits=t4::lookup(B,fine->size());
     const Eigen::Matrix4d tab=(ta*tb.inverse()).cast<double>();
     for(const auto& h:A)if(const auto* b=hits[h.id]) {
       if(!h.detail&&!b->detail)continue;
       const double offset=std::abs(h.n.dot(h.q-tab.block<3,3>(0,0)*b->q-tab.block<3,1>(0,3)));
       const bool selected=offset>=.025&&std::abs(h.n.dot(tab.block<3,3>(0,0)*b->n))>=.90;
       const auto src=(*fine)[h.id].getVector3fMap();
       mode_geometry<<frame<<','<<i<<','<<raw_ids[h.id]<<','<<h.detail<<','<<b->detail<<','<<selected;
       csv(mode_geometry,h.q);csv(mode_geometry,b->q);
       csv(mode_geometry,(ta.block<3,3>(0,0)*src+ta.block<3,1>(0,3)).eval());
       csv(mode_geometry,(tb.block<3,3>(0,0)*src+tb.block<3,1>(0,3)).eval());
       mode_geometry<<','<<h.r<<','<<b->r<<','<<offset<<'\n';
     }
   }
 }
}
