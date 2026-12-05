"""Apply T7 directional controls to a private copy of the verified T5 build."""
from pathlib import Path
import shutil
import sys

src, include, out = map(Path,sys.argv[1:])
out.mkdir(parents=True,exist_ok=True)
shutil.copytree(src/"hdl_localization",out/"hdl_localization",dirs_exist_ok=True)
ukf=out/"kkl/alg/unscented_kalman_filter.hpp"
ukf.parent.mkdir(parents=True,exist_ok=True)


def patch(path, edits, source=None):
    text=(source or path).read_text()
    for a,b in edits:
        if text.count(a)!=1:
            raise ValueError(f"unexpected upstream source: {path}, {a[:60]}")
        text=text.replace(a,b)
    path.write_text(text)


patch(ukf,[
    ("void correct(const VectorXt& measurement) {",
     "void correct(const VectorXt& measurement, const MatrixXt& L = MatrixXt()) {"),
    ("    kalman_gain = sigma * expected_measurement_cov.inverse();",
     """    if (L.rows()) {
      const MatrixXt S = L * expected_measurement_cov * L.transpose();
      kalman_gain = S.ldlt().solve(L * sigma.transpose()).transpose();
      const VectorXt innovation = L * (measurement - expected_measurement_mean);
      mean = (ext_mean_pred + kalman_gain * innovation).head(N);
      cov = (ext_cov_pred - kalman_gain * S * kalman_gain.transpose()).topLeftCorner(N,N);
      return;
    }
    kalman_gain = sigma * expected_measurement_cov.inverse();""")
],include/"kkl/alg/unscented_kalman_filter.hpp")
patch(out/"hdl_localization/pose_estimator.hpp",[
    ("  DecisionHook decision_hook;","  DecisionHook decision_hook;\n  Eigen::Vector3f direction_axis=Eigen::Vector3f::Zero();\n  char direction_action='N';")
])
patch(out/"tracker.cpp",[
    ("  ukf->correct(observation);", """  const Eigen::MatrixXf noise=ukf->getMeasurementNoiseCov();
  if(direction_action=='J'){
    Eigen::VectorXf v=Eigen::VectorXf::Zero(7);
    v.head<3>()=direction_axis.normalized();
    ukf->setMeasurementNoiseCov(noise + .99f*v*v.transpose());
    ukf->correct(observation);
    ukf->setMeasurementNoiseCov(noise);
  } else if(direction_action=='K'){
    const Eigen::Vector3f w=direction_axis.normalized(),a=w.unitOrthogonal(),b=w.cross(a);
    Eigen::MatrixXf L=Eigen::MatrixXf::Zero(6,7);
    L.block<1,3>(0,0)=a.transpose();L.block<1,3>(1,0)=b.transpose();
    L.bottomRightCorner(4,4).setIdentity();
    ukf->correct(observation,L);
  } else {
    ukf->correct(observation);
  }""")
],src/"tracker.cpp")
patch(out/"causal.cpp",[
    ('    auto t5_seed=file(','''    auto direction_log=file(out/"directional.csv","frame,stamp_ns,arm,action,ratio,hits,weak_innovation_m,axis_x,axis_y,axis_z,det_s");
    auto t5_seed=file('''),
    ("      if(mode!=\"A\") tracker.decision_hook=", """      tracker.direction_action='N';
      if(mode!="A") tracker.decision_hook="""),
    ("          if(t5_arm=='G'){", """          if(t5_arm=='J'||t5_arm=='K'){
            const auto begin=Clock::now();
            const auto small=t3::voxel(raw,.20);
            const auto stats=t3::geometry(*small,base,t3_map->pairs(*small,base));
            z.ratio=stats.ratio;z.axis=stats.axis;z.geometry_hits=stats.count;
            z.trigger=z.ratio<.05&&stats.count>=250;
            z.det_s=elapsed(begin);
            if(z.trigger){
              tracker.direction_action=t5_arm;
              tracker.direction_axis=z.axis.cast<float>();
            }
            direction_log<<frame<<','<<ns<<','<<t5_arm<<','<<tracker.direction_action<<','
              <<z.ratio<<','<<z.geometry_hits<<','
              <<z.axis.dot((base.block<3,1>(0,3)-initial.block<3,1>(0,3)).cast<double>())<<','
              <<z.axis.x()<<','<<z.axis.y()<<','<<z.axis.z()<<','<<z.det_s<<'\\n';
          }else if(t5_arm=='G'){""")
],src/"causal.cpp")
