#include "bias_fine.hpp"
#include <iostream>

int main(){
 std::mt19937 rng(514);
 std::uniform_real_distribution<double> u(-.25,.25),v(-1.,1.);
 double worst=0.;
 for(int trial=0;trial<200;++trial){
   std::vector<t4::Sample> data;
   for(int i=0;i<23;++i)data.push_back({i,u(rng),v(rng),std::abs(v(rng))});
   const double x=t4::exact(data,-.12,.12);
   if(!std::isfinite(x)||x<-.12||x>.12)return 1;
   const double value=t4::objective(data,x);
   for(int i=0;i<=2400;++i){
     const double grid=-.12+i*.0001;
     worst=std::max(worst,value-t4::objective(data,grid));
   }
 }
 if(worst>1e-10)return 2;
 if(std::abs(t4::exact({{0,.04,1.,1.}},-.06,.03)+.04)>1e-10)return 3;
 if(std::abs(t4::exact({{0,.06,1.,1.}},-.05,.03)+.05)>1e-10)return 4;
 std::cout<<"200 sampled controls plus stationary and constrained endpoint cases. Maximum excess cost "<<worst<<'\n';
}
