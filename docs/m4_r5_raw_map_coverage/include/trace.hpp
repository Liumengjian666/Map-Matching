#pragma once
#include <bievr_lio/ls_optimizer.h>
#include <array>

namespace bievr {

struct SupportCounts {
  size_t no_chart=0, out_of_pixels=0, empty_mask=0, nearest=0;
  size_t missing_u=0, missing_v=0;
  void merge(const SupportCounts& b){
    no_chart+=b.no_chart;out_of_pixels+=b.out_of_pixels;empty_mask+=b.empty_mask;
    nearest+=b.nearest;missing_u+=b.missing_u;missing_v+=b.missing_v;
  }
};

struct ObservedAccumulator : Accumulator {
  SupportCounts support;
  Matrix66 group_a=Matrix66::Zero();
  size_t a_count=0;
  void merge(const ObservedAccumulator& b){
    Accumulator::merge(b);
    support.merge(b.support);
    group_a+=b.group_a;
    a_count+=b.a_count;
  }
};

struct IterationTrace {
  Transform pose=Transform::Identity();
  Matrix66 H=Matrix66::Zero(),group_a=Matrix66::Zero();
  Vector6 b=Vector6::Zero();
  SupportCounts support;
  size_t count=0,a_count=0;
  std::array<char,20> trials{};
  size_t attempts=0;
};

struct MatchTrace {
  // RegistrationConfig defaults to 20 outer iterations and 20 attempts.
  std::array<IterationTrace,20> iterations;
  size_t size=0;
  const BIEVRMap* map=nullptr;
  void reset(){
    size=0;
    map=nullptr;
  }
};

} // namespace bievr
