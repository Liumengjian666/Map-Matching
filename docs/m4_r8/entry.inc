#include "bridge.h"
struct Mix8: pcl::Registration<Point,Point>{
 Receipt last{};
 void computeTransformation(Cloud& output,const Pose& init) override{
   last=align8(&input_->front().x,input_->size(),sizeof(Point)/4,init.data(),final_transformation_.data());
   converged_=last.hits>=250;
   pcl::transformPointCloud(*input_,output,final_transformation_);
 }
};
int main(int argc,char **argv){
 try{
 const fs::path dir=argv[1],out=argv[3];need(fs::create_directory(out),"exists");
 auto t0=Clock::now();
 auto target=load(argv[2]);double loadtime=elapsed(t0)*1000;
 build8(&target->front().x,target->size(),sizeof(Point)/4,std::string(argv[4])=="H1",argv[3]);
 std::ofstream(out/"load")<<loadtime;
 int count=std::stoi(argv[5]);
 auto *m=new Mix8;
 pcl::Registration<Point,Point>::Ptr registration(m);m->setInputTarget(target);m->setMaximumIterations(35);
 auto result=file(out/"layers.csv","frame,stamp_ns,input,initial,end,match_ms,fine_mass,it,moves,hits,fine,tests,updates,load_ms,total_ms");
 auto write=[&](int i,uint64_t s,int n,int upd,double ld,double total){
 auto a=m->last;
 need(std::isfinite(a.start)&&std::isfinite(a.end)&&a.end<=a.start+1e-8&&a.hits<=n&&a.fine<=a.hits,"bad objective");
 result<<i<<','<<s<<','<<n<<','<<a.start<<','<<a.end<<','<<a.ms<<','<<a.mass<<','<<a.it<<','<<a.moves<<','<<a.hits<<','<<a.fine<<','<<a.queries<<','<<upd<<','<<ld<<','<<total<<std::endl;
 };
 if(count<0){
 check8();
 std::ifstream src(dir);int id;std::string name;Pose tc;
 auto poses=file(out/"fixed","frame,seed,final");
 while(src>>id>>name){
 for(int j=0;j<16;j++)src>>tc(j/4,j%4);
 auto cloud=downsample(load(name));Cloud dst;
 m->setInputSource(cloud);m->align(dst,tc);
 write(id,0,cloud->size(),0,0,0);poses<<id;pose_csv(poses,tc);pose_csv(poses,m->getFinalTransformation());poses<<std::endl;
 }return 0;
 }
