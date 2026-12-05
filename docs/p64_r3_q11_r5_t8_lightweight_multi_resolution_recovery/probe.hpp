#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <x86intrin.h>
#include <chrono>
#include <cstdlib>
#include <ostream>
namespace t8p {
using Clock=std::chrono::steady_clock;
enum Stage {Off,Predict,Native,Diagnostics,Detection,Prepare,Coarse,Bank,Modes,Rank,Fine,Guard,UKF,StageCount};
enum Metric {Wall,Eval,Transform,Query,Pairs,Score,Jac,Grad,Hess,Algebra,FineCost,Covariance,
             EvalJ,EvalH,Queries,Leaves,Profiles,Iterations,Steps,FineQueries,FineBatches,MetricCount};
inline const char* stages[]={"off","imu_predict","native_ndt","native_diagnostics","detection","prepare","coarse_profile","candidate_bank","mode_refinement","candidate_ranking","point_plane_refinement","strong_guard","ukf_correct"};
inline const char* metrics[]={"wall","evaluate","transform","map_query","build_pairs","score","point_jacobian","gradient","hessian","optimizer_algebra","fine_cost","covariance","evaluations_j","evaluations_h","ndt_queries","ndt_voxel_pairs","profiles","iterations","accepted_steps","fine_queries","fine_batches"};
inline thread_local Stage phase=Off;
inline thread_local std::array<std::array<long long,MetricCount>,StageCount> totals{};
inline const bool deep=std::getenv("T8_DEEP")!=nullptr;
inline constexpr unsigned sample_period=257;
inline thread_local std::array<unsigned,MetricCount> sampled{};
inline bool detail(Metric m){
 return deep&&phase>=Detection&&phase<=Guard&&(++sampled[m]%sample_period==1);
}
// For high-frequency kernel samples, use the local invariant x86 counter.
inline std::uint64_t cycles(){
 _mm_lfence();
 auto t=__rdtsc();
 _mm_lfence();
 return t;
}
struct CounterCalibration {
 double ns_per_cycle=0.;
 std::uint64_t baseline=0;
 CounterCalibration(){
   std::array<std::uint64_t,3000> v{};
   for(auto& x:v){const auto a=cycles();x=cycles()-a;}
   std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());
   baseline=v[v.size()/2];
   const auto t=Clock::now();
   const auto a=cycles();
   auto now=t;
   do{now=Clock::now();}while(now-t<std::chrono::milliseconds(150));
   ns_per_cycle=double(std::chrono::duration_cast<std::chrono::nanoseconds>(now-t).count())/(cycles()-a);
 }
};
inline const CounterCalibration& calibration(){static const CounterCalibration c;return c;}
inline const auto* calibrated=deep?&calibration():nullptr;
inline void add(Metric m,long long x=1){if(phase!=Off)totals[phase][m]+=x;}
struct Tick {
 Stage stage;
 Metric metric;
 Clock::time_point begin;
 unsigned multiplier;
 std::uint64_t start_cycles;
 Tick(Metric m,bool enabled=true,unsigned scale=1):stage(enabled?phase:Off),metric(m),begin(stage==Off||scale>1?Clock::time_point{}:Clock::now()),multiplier(scale),
                start_cycles(stage!=Off&&scale>1?cycles():0){}
 void close(){
   if(stage==Off)return;
   if(multiplier>1){
     const auto elapsed=cycles()-start_cycles;
     const auto& c=*calibrated;
     if(elapsed>c.baseline)totals[stage][metric]+=static_cast<long long>(multiplier*(elapsed-c.baseline)*c.ns_per_cycle);
   }else totals[stage][metric]+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
   stage=Off;
 }
 ~Tick(){close();}
};
struct Phase {
 Stage previous;
 Tick clock;
 explicit Phase(Stage next):previous(phase),clock((phase=next,Wall)){}
 ~Phase(){clock.close();phase=previous;}
};
inline void dump(std::ostream& out,int frame){
 for(int s=1;s<StageCount;++s)for(int m=0;m<MetricCount;++m)
   if(totals[s][m])out<<frame<<','<<stages[s]<<','<<metrics[m]<<','<<totals[s][m]<<','<<(m<EvalJ?"ns":"count")<<'\n';
}
}
