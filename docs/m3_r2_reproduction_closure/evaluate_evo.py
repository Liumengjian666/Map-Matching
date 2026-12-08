#!/usr/bin/env python3
"""Audit existing BIEVR IMU poses against the position-only ENWIDE prism track."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from evo.core import metrics, sync, trajectory

LEVER = np.array([-.006253, .011775, .10825])


def path(t, xyz, quat):
    return trajectory.PoseTrajectory3D(positions_xyz=xyz,
                                      orientations_quat_wxyz=quat[:, [3, 0, 1, 2]],
                                      timestamps=t)


def chord(xyz):
    return float(np.linalg.norm(xyz[-1]-xyz[0]))


def traveled(xyz):
    return float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum())


def evaluate(bievr, reference, scan_count, origin="enwide"):
    q=np.loadtxt(bievr)
    ref=np.loadtxt(reference)
    if q.shape[1]!=8 or ref.shape[1]!=8 or not np.isfinite(q).all() or not np.isfinite(ref[:,:4]).all():
        raise ValueError("invalid TUM rows")
    if np.any(np.diff(q[:,0])<=0) or np.any(np.diff(ref[:,0])<=0):
        raise ValueError("non-increasing timestamp in pose file")
    gamma_rotation=Rotation.from_quat([-.00492765,.00575961,.0117651,.999901])
    gamma_eval=-gamma_rotation.inv().apply([.00947221,-.308202,-.365733])
    translation={
        "enwide": LEVER, "geode_native": np.zeros(3),
        "geode_toolkit_imu": gamma_eval,
        "geode_toolkit_lidar": gamma_eval+np.array([.04165,.02326,-.0284]),
    }[origin]
    p=q[:,1:4]+Rotation.from_quat(q[:,4:8]).apply(translation)
    truth=path(ref[:,0],ref[:,1:4],np.tile([0.,0.,0.,1.],(len(ref),1)))
    estimate=path(q[:,0],p,q[:,4:8])
    tolerance=.020 if origin=="enwide" else .060
    gt, est=sync.associate_trajectories(truth,estimate,max_diff=tolerance)
    reference_overlap=int(((ref[:,0]>=q[0,0]-tolerance)&(ref[:,0]<=q[-1,0]+tolerance)).sum())
    raw=est.positions_xyz.copy()
    shift=gt.timestamps-est.timestamps
    gt_xyz=gt.positions_xyz
    rot,translation,scale=est.align(gt,correct_scale=False,correct_only_scale=False)
    assert scale==1.0 and np.isclose(np.linalg.det(rot),1.)
    ape=metrics.APE(metrics.PoseRelation.translation_part)
    relative=metrics.RPE(metrics.PoseRelation.point_distance_error_ratio,delta=10.,
                         delta_unit=metrics.Unit.meters,rel_delta_tol=.10,
                         all_pairs=True,pairs_from_reference=True)
    ape.process_data((gt,est))
    relative.process_data((gt,est))
    relative_distance=metrics.RPE(metrics.PoseRelation.point_distance,delta=10.,
                                  delta_unit=metrics.Unit.meters,rel_delta_tol=.10,
                                  all_pairs=True,pairs_from_reference=True)
    relative_distance.process_data((gt,est))
    value=lambda x: float(x.get_statistic(metrics.StatisticsType.rmse))
    result={
        "input_clouds":scan_count,"output_poses":len(q),"output_coverage":len(q)/scan_count,
        "ref_raw_samples":len(ref),"associated":gt.num_poses,"ref_coverage_of_output":gt.num_poses/len(q),
        "ref_coverage_of_input":gt.num_poses/scan_count,
        "ref_coverage_of_overlap_reference":gt.num_poses/reference_overlap,
        "reference_overlap_rows":reference_overlap,"max_diff_s":tolerance,"assoc_max_ms":float(np.max(abs(shift))*1000),
        "assoc_p95_ms":float(np.quantile(abs(shift),.95)*1000),"ate_se3_rmse_m":value(ape),
        "rpe_10m_chord_ratio_rmse_percent":value(relative),
        "rpe_10m_nominal_rmse_percent":10.*value(relative_distance),
        "rpe_10m_point_distance_rmse_m":value(relative_distance),
        "rpe_pairs":len(relative.error),"scale":scale,
        "matched_start_time":float(est.timestamps[0]),"matched_end_time":float(est.timestamps[-1]),
        "end_uncovered_output_s":float(q[-1,0]-est.timestamps[-1]),
        "path_est_m_matched":traveled(raw),"path_ref_m_matched":traveled(gt_xyz),
        "chord_est_m_matched":chord(raw),"chord_ref_m_matched":chord(gt_xyz),
        "chord_est_m_full":chord(p),"path_est_m_full":traveled(p),
        "pose_origin":origin,"alignment_rotation":rot.tolist(),
        "alignment_translation":translation.tolist()
    }
    return result


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("trajectory",type=Path)
    parser.add_argument("reference",type=Path)
    parser.add_argument("scan_count",type=int)
    parser.add_argument("output",type=Path)
    parser.add_argument("--origin",default="enwide",
                        choices=["enwide","geode_native","geode_toolkit_imu","geode_toolkit_lidar"])
    args=parser.parse_args()
    result=evaluate(args.trajectory,args.reference,args.scan_count,args.origin)
    args.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
