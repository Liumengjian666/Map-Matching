#include "scoring_profile.hpp"
#include <pcl/io/pcd_io.h>
#include <cstdio>
#include <cstdint>
#include <memory>

namespace {
using Matrix = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;

struct Context {
  q1::Scorer scorer;
  q1::Cloud::Ptr source;
  q1::Cloud::Ptr subset{new q1::Cloud};
  explicit Context(const q1::Cloud::Ptr& target, const q1::Cloud::Ptr& input)
      : scorer(target), source(input) {}
};

q1::Cloud::Ptr load(const char* path) {
  q1::Cloud::Ptr cloud(new q1::Cloud);
  if (pcl::io::loadPCDFile(path, *cloud) < 0 || cloud->empty())
    throw std::runtime_error(path);
  return cloud;
}
}

extern "C" {
void* open_ndt(const char* map, const char* scan) {
  try {
    return new Context(load(map), load(scan));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return nullptr;
  }
}

void close_ndt(void* context) { delete static_cast<Context*>(context); }

int set_subset(void* context, const int32_t* ids, int size) {
  auto& ctx = *static_cast<Context*>(context);
  ctx.subset.reset(new q1::Cloud);
  ctx.subset->reserve(size);
  for (int i = 0; i < size; ++i) {
    if (ids[i] < 0 || static_cast<std::size_t>(ids[i]) >= ctx.source->size())
      return 0;
    ctx.subset->push_back((*ctx.source)[ids[i]]);
  }
  return size > 0;
}

double score_ndt(void* context, const double* pose, int* associated) {
  auto& ctx = *static_cast<Context*>(context);
  const auto score = ctx.scorer.fixed(*ctx.subset, Eigen::Map<const Matrix>(pose).cast<float>());
  *associated = score.associated;
  return score.native;
}

void fit_ndt(void* context, double* pose, int* status) {
  auto& ctx = *static_cast<Context*>(context);
  Eigen::Map<Matrix> t(pose);
  q1::Cloud final;
  ctx.scorer.setInputSource(ctx.subset);
  ctx.scorer.align(final, t.cast<float>());
  t = ctx.scorer.getFinalTransformation().cast<double>();
  status[0] = ctx.scorer.getFinalNumIteration();
  status[1] = ctx.scorer.hasConverged();
}
}
