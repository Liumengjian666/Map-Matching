"""Generate an isolated weighted version of the exact frozen NDT headers."""
import argparse
import hashlib
from pathlib import Path

HASHES = {
    "ndt_omp.h": "69b62312c2c7bc5dc605c0dfd267ee0e1f1c12a69d10e673de2213427ddbc556",
    "ndt_omp_impl.hpp": "2911cd75bf11e8674ffe72c411466abf99705204062b5f86cb71d7eb78cdb80d",
}


def replace(text, old, new, count=1):
    if text.count(old) != count:
        raise ValueError(f"unexpected upstream signature: {old}")
    return text.replace(old,new)


def generate(root,out):
    out.mkdir(parents=True,exist_ok=True)
    h, impl = [checked(root,name) for name in HASHES]
    rename=lambda text:text.replace("NormalDistributionsTransform","WeightedNormalDistributionsTransform")
    h=rename(h).replace("PCL_REGISTRATION_NDT_OMP_H_","T2_WEIGHTED_REGISTRATION_NDT_OMP_H_")
    impl=rename(impl).replace("PCL_REGISTRATION_NDT_OMP_IMPL_H_","T2_WEIGHTED_REGISTRATION_NDT_OMP_IMPL_H_")
    impl=replace(impl,'#include "ndt_omp.h"','#include "weighted_ndt.h"')
    start=h.index("\tenum NeighborSearchMethod")
    h=h[:start]+h[h.index("};",start)+2:]
    h=replace(h,'#include "voxel_grid_covariance_omp.h"','#include <pclomp/ndt_omp.h>\n#include <numeric>\n#include <stdexcept>')
    h=replace(h,"virtual ~WeightedNormalDistributionsTransform() {}",'''virtual ~WeightedNormalDistributionsTransform() {}

        void setSourceWeights(std::vector<double> weights) {
          if (weights.size() != input_->size())
            throw std::invalid_argument("one weight per source point is required");
          for (const double weight : weights)
            if (!std::isfinite(weight) || weight < 0)
              throw std::invalid_argument("weights must be finite and nonnegative");
          const double mass = std::accumulate(weights.begin(), weights.end(), 0.);
          if (!(mass > 0) || !std::isfinite(mass))
            throw std::invalid_argument("finite positive total weight is required");
          weights_ = std::move(weights);
          weight_mass_ = mass;
        }

        using PoseTrace = std::vector<Eigen::Matrix4f,Eigen::aligned_allocator<Eigen::Matrix4f>>;
        PoseTrace iteration_poses;
        unsigned line_search_hessian_calls = 0;''')
    h=replace(h,"double trans_probability_;","double trans_probability_;\n        std::vector<double> weights_;\n        double weight_mass_ = 0.;")
    h=replace(h,"const Eigen::Vector3d &x_trans, const Eigen::Matrix3d &c_inv) const;",
        "const Eigen::Vector3d &x_trans, const Eigen::Matrix3d &c_inv, double weight) const;")
    impl=replace(impl,"  nr_iterations_ = 0;","""  if (weights_.size() != input_->size())
    throw std::invalid_argument("missing or stale source weights");
  iteration_poses.clear();
  line_search_hessian_calls = 0;
  nr_iterations_ = 0;""")
    impl=replace(impl,"    nr_iterations_++;","    iteration_poses.push_back(final_transformation_);\n    nr_iterations_++;")
    impl=replace(impl,"score / static_cast<double> (input_->points.size ())","score / weight_mass_",2)
    impl=replace(impl,"score += scores[i];\n\t\tscore_gradient += score_gradients[i];\n\t\thessian += hessians[i];",
        "score += weights_[i] * scores[i];\n\t\tscore_gradient += weights_[i] * score_gradients[i];\n\t\thessian += weights_[i] * hessians[i];")
    impl=replace(impl,"updateHessian (hessian, point_gradient_, point_hessian_, x_trans, c_inv);",
        "updateHessian (hessian, point_gradient_, point_hessian_, x_trans, c_inv, weights_[idx]);")
    i=impl.index("::updateHessian (")
    a,b=impl[:i],impl[i:]
    b=b.replace("const Eigen::Matrix3d &c_inv) const","const Eigen::Matrix3d &c_inv, double weight) const",1)
    b=b.replace("e_x_cov_x *= gauss_d1_;","e_x_cov_x *= gauss_d1_;\n  e_x_cov_x *= weight;",1)
    impl=a+b
    impl=replace(impl,"  if (step_iterations)\n    computeHessian (hessian, trans_cloud, x_t);",
        "  if (step_iterations) {\n    ++line_search_hessian_calls;\n    computeHessian (hessian, trans_cloud, x_t);\n  }")
    (out/"weighted_ndt.h").write_text(h)
    (out/"weighted_ndt_impl.hpp").write_text(impl)


def checked(root,name):
    payload=(root/name).read_bytes()
    if hashlib.sha256(payload).hexdigest()!=HASHES[name]:
        raise ValueError(f"unexpected SHA-256 for {name}")
    return payload.decode()


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    options=parser.parse_args()
    generate(options.source,options.output)
