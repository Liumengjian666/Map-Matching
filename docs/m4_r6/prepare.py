from pathlib import Path
m=Path('/home/jian/m8_full_ws')
s=(m/'run/build/causal.cpp').read_text()
s=s.replace('int main(int argc,char** argv) {',r'''
struct Scale: m1::Matcher {
 float h;
 Scale(Cloud::ConstPtr target,float r,int limit):m1::Matcher(target),h(r){
    if(r!=1){setResolution(r);setInputTarget(target);}
    setMaximumIterations(limit);setNumThreads(8);
 }
 void receipt(std::ostream& f,double ms){
   size_t good=0,pts=0;
   for(auto& k:cells())if(k.second.getPointCount()>=6){
     ++good;pts+=k.second.getPointCount();
   }
   f<<h<<','<<cells().size()<<','<<good<<','<<pts<<','<<ms<<','<<t11_rss_kib()<<std::endl;
 }
 int support(const Cloud& c,const Pose& t,bool probe=false){
    int hits=0;
    std::vector<TargetGridLeafConstPtr> nn;
    size_t n=probe?std::min<size_t>(1024,c.size()):c.size();
    for(size_t i=0;i<n;i++){
       Point p=c[i*c.size()/n];
       p.getVector3fMap()=(t*p.getVector4fMap()).head<3>().eval();
       target_cells_.getNeighborhoodAtPoint7(p,nn);
       for(auto l:nn)if(l->getPointCount()>=6 && (l->getMean()-p.getVector3fMap().cast<double>()).squaredNorm()<=(probe?.0625:3*h*h)){hits++;break;}
    }
    return hits;
 }
 bool valid(const Pose& t,int n){
   return n>=250 && hasConverged() && t.allFinite() && fabs(t.block<3,3>(0,0).determinant()-1)<.001;
 }
};
int main(int argc,char** argv) {''')
s=s.replace('auto target=load(map);','auto load_begin=Clock::now(); auto target=load(map);')
s=s.replace('auto* ndt=gicp_baseline?nullptr:new m1::Matcher(target);',r'''
    auto arm6=t10::option("SCALE_ARM","A");
    bool cascade=arm6=="C"||arm6=="D";
    auto receipt6=file(out/"map6.csv","resolution,occupied,legal,points_in_legal,build_ms,rss_kib");
    memory_log<<"pcd_ms,"<<elapsed(load_begin)*1000<<std::endl;
    auto begin6=Clock::now();
    auto* ndt=new Scale(target,arm6=="B"?.5:1,cascade?25:35);
    ndt->receipt(receipt6,elapsed(begin6)*1000);
    begin6=Clock::now();
    std::unique_ptr<Scale> second(cascade?new Scale(target,.5,25):nullptr);
    if(second)second->receipt(receipt6,elapsed(begin6)*1000);
    auto detail6=file(out/"layers.csv","frame,stamp_ns,input,n1,n05,i1,i05,coarse_valid,fine_valid,delta_m,probe1,probe05,decision,updates,correct_ms");
''')
s=s.replace('tracker.correct(stamp,actual_scan);',r'''
        int n1=-1,n05=-1,i1=-1,i05=-1,p1=-1,p05=-1;
        double delta=-1; bool ok1=false,ok05=false;std::string pick="REJECT";
        auto original6=tracker.decision_hook;
        tracker.decision_hook=[&](const Pose& initial,Pose& t){
          if(!original6(initial,t))return false;
          int hits=ndt->support(*actual_scan,t);
          bool ok=ndt->valid(t,hits);
          if(arm6=="B"){n05=hits;i05=ndt->getFinalNumIteration();ok05=ok;if(ok)pick="FINE";else actual="PROPAGATE";return ok;}
          n1=hits;i1=ndt->getFinalNumIteration();ok1=ok;
          if(!ok&&cascade){actual="PROPAGATE";return false;}
          pick="COARSE";
          if(!cascade)return true;
          if(arm6=="D"){
            p1=ndt->support(*actual_scan,t,true);p05=second->support(*actual_scan,t,true);
            int n=std::min<int>(1024,actual_scan->size());
            if(2*p1>=n||p05<250||2*p05<=n)return true;
          }
          Cloud tmp;
          second->setInputSource(actual_scan);second->align(tmp,t);
          Pose u=second->getFinalTransformation();i05=second->getFinalNumIteration();
          if(u.allFinite()){
            delta=(t-u).block<3,1>(0,3).norm();
            n05=second->support(*actual_scan,u);
            ok05=second->valid(u,n05);
            if(ok05){t=u;pick="FINE";}
          }
          return true;
        };
        tracker.correct(stamp,actual_scan);
        tracker.decision_hook=original6;
        detail6<<frame<<','<<ns<<','<<actual_scan->size()<<','<<n1<<','<<n05<<','<<i1<<','<<i05<<','<<ok1<<','<<ok05<<','<<delta<<','<<p1<<','<<p05<<','<<pick<<','<<tracker.map_updates-before<<','<<elapsed(align_start)*1000<<std::endl;
''')
Path('run/build/causal.cpp').write_text(s)
r=(m/'docs/m8_full/run_case.sh').read_text().replace('A) ;;','A|B|C|D) ;;').replace('env   OMP','env SCALE_ARM="$arm" OMP')
Path('run/build/run.sh.template').write_text(r)
