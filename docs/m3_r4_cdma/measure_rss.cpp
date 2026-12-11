#include "attributes.hpp"
#include <iostream>

long rss() {
  std::ifstream status("/proc/self/smaps_rollup");
  for(std::string line;std::getline(status,line);)
    if(line.rfind("Rss:",0)==0)return std::stol(line.substr(4));
  throw std::runtime_error("Cannot read resident pages");
}

int main(int argc,char** argv) {
  if(argc!=2) return 2;
  (void)rss();
  const auto before=rss();
  const cdma::Table active(argv[1]);
  const auto after=rss();
  std::cout<<active.bytes()<<','<<before<<','<<after<<','<<after-before<<'\n';
}
