#pragma once
#include <cstdlib>
#include <string>

namespace t9 {
inline const std::string variant = [] {
  const char* value = std::getenv("T9_VARIANT");
  return std::string(value ? value : "D0");
}();
inline bool skip_unused_hessian() { return variant != "D0"; }
inline bool scalar_trials() { return variant != "D0" && variant != "D1"; }
inline bool reuse_bank() { return variant.size()==2 && variant[0]=='E'; }
inline bool cache() { return variant=="G1"; }
inline bool bounds() { return variant=="F0"||variant=="F1"||variant=="F2"; }
inline bool audit() { return std::getenv("T9_AUDIT") != nullptr; }
}
