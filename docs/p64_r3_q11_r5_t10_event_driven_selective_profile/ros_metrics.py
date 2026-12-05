"""Aggregate completed real ROS1 callbacks and UKF prediction telemetry."""
import csv
import shutil
from pathlib import Path
import sys

import numpy as np

root,out=map(Path,sys.argv[1:3])


def load(path):
    with path.open() as source:return list(csv.DictReader(source))


def stats(values):
    return [np.median(values),np.percentile(values,95),max(values)] if values else [""]*3


with (out/"ROS1_RUNTIME.csv").open("w") as target, (out/"ROS1_FRAME_TIMING.csv").open("w") as trace:
    table=csv.writer(target,lineterminator="\n")
    table.writerow(["rate","arm","scans","searches","admitted","wall_throughput_hz",
                    "arrival_rate_hz","latency_median_ms","latency_p95_ms","latency_max_ms",
                    "peak_backlog","maximum_stamp_lag_ms","maximum_output_gap_ms",
                    "maximum_predict_wall_gap_ms","after_search_predict_wall_gap_ms",
                    "maximum_predict_sensor_gap_ms","maximum_updates","sensor_stamp_order"])
    events=csv.writer(trace,lineterminator="\n")
    events.writerow(["rate","arm","frame","stamp_ns","arrival_mono_ns","output_mono_ns","latency_ms",
                     "backlog","peak_backlog","stamp_lag_ms","output_gap_ms","sensor_step_ms",
                     "risk_state","risk_reason","search","admitted","guard","predict_wall_gap_ms",
                     "predict_sensor_gap_ms","imu_samples"])
    for path in sorted(root.glob("*/*")):
        if not (path/"topics.txt").exists():continue
        seq=load(path/"session/timing.csv")
        pred={r["frame"]:r for r in load(path/"session/track/t10_prediction_timing.csv")}
        trajectory=load(path/"session/track/trajectory.csv")
        rate,arm=path.parent.name,path.name
        assert len(seq)==len(trajectory)==len(pred)==24
        assert all(x["stamp_ns"]==y["stamp_ns"] for x,y in zip(seq,trajectory))
        stamp_order=all(int(x["stamp_ns"])<int(y["stamp_ns"]) for x,y in zip(seq,seq[1:]))
        assert stamp_order and max(int(r["updates"]) for r in trajectory)<=1
        arrivals=[int(r["arrival_mono_ns"]) for r in seq]
        end=int(seq[-1]["output_mono_ns"])
        platform_span=end-arrivals[0]
        arrival_span=arrivals[-1]-arrivals[0]
        search=sum(int(q["search"]) for q in seq)
        recovery_gaps=[float(pred[seq[i+1]["frame"]]["maximum_predict_wall_gap_ms"])
                       for i,q in enumerate(seq[:-1]) if q["search"]=="1"]
        table.writerow([rate,arm,len(seq),search,sum(int(q["admitted"]) for q in seq),
                        1e9*len(seq)/platform_span,1e9*(len(seq)-1)/arrival_span,
                        *stats([float(q["latency_ms"]) for q in seq]),
                        max(int(q["peak_backlog"]) for q in seq),max(float(q["stamp_lag_ms"]) for q in seq),
                        max(float(q["output_gap_ms"]) for q in seq[1:]),
                        max(float(q["maximum_predict_wall_gap_ms"]) for q in pred.values()),
                        max(recovery_gaps) if recovery_gaps else "",
                        max(float(q["maximum_predict_sensor_gap_ms"]) for q in pred.values()),
                        max(int(q["updates"]) for q in trajectory),stamp_order])
        for q in seq:
            events.writerow([rate,arm,*q.values(),*list(pred[q["frame"]].values())[1:]])
        if rate in {"native","raw_rate"} and arm=="T10":
            shutil.copyfile(path/"topics.txt",out/"ROS1_T10_TOPICS.txt")
            shutil.copyfile(path/"session/track/trajectory.csv",out/"ROS1_T10_TRACK.csv")
            shutil.copyfile(path/"session/track/t5_events.csv",out/"ROS1_T10_EVENTS.csv")
