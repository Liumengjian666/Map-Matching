#pragma once
#include <cmath>
#include <cstddef>
namespace bievr {
constexpr double cap=.5*.1*.1;
struct Trial {
  size_t current=0,support=0,common=0;
  double shared=0,penalty=0,recovery=0,y0=0,yi=0,pred=0;
  void add(double a,double b){
    current+=a>=0;support+=b>=0;
    if(a>=0 && b>=0){++common;shared+=a-b;}
    else if(a>=0)penalty+=cap-a;
    else if(b>=0)recovery+=cap-b;
  }
  double coarse_gain()const{return shared-penalty+recovery;}
  double fine_gain()const{return y0-yi-coarse_gain();}
  bool enough(size_t n)const{return 20*support>=19*n;}
  const char* decision(size_t n)const{
    if(!std::isfinite(pred)||!std::isfinite(yi)||!std::isfinite(y0)||!std::isfinite(shared)||!(pred>0))return "model";
    if(!enough(n))return "coverage";
    if(shared<0)return "intersection";
    if(!(yi<y0)||!std::isfinite((y0-yi)/pred))return "objective";
    return "accept";
  }
};
}
