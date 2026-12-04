"""Tie full sensor decoding to the archived replay without aligning either reference."""
import argparse
import json
from pathlib import Path

import numpy as np

from fixture import records


def summarize(a):
    completed=json.loads((a.sensor/"stream_result.json").read_text())
    scans=records(a.sensor/"scan_time.csv")
    imu=records(a.sensor/"imu.csv")
    s=np.array([int(row["header_ns"]) for row in scans],np.int64)
    i=np.array([int(row["ns"]) for row in imu],np.int64)
    reference={int(row["stamp_ns"]) for row in records(a.trajectory) if None not in row.values()}
    if not (completed["clean_ros_parser_eof"] and completed["exhausted"]):
        raise ValueError("sensor reader did not end cleanly at the delimiter")
    if len(scans)!=completed["messages"]["/os_cloud_node/points"] or len(imu)!=completed["messages"]["/stim300/imu/data_raw"]:
        raise ValueError("audit count and decoded topic count differ")
    if not np.all(np.diff(s)>0) or not np.all(np.diff(i)>0):
        status="RAW_HEADER_NOT_STRICTLY_MONOTONE"
    else:
        status="RAW_HEADERS_STRICTLY_MONOTONE"
    ordered_imu=np.sort(i)
    j=np.clip(np.searchsorted(ordered_imu,s),1,len(ordered_imu)-1)
    nearest=np.minimum(abs(ordered_imu[j]-s),abs(ordered_imu[j-1]-s))
    ms=lambda value:float(np.median(value)*1e-6)
    before=[int(stamp) for stamp in s if stamp<min(reference)]
    after=[int(stamp) for stamp in s if stamp>max(reference)]
    timings=dict(raw_scans=len(scans),imu_messages=len(imu),clock_status=status,
       median_scan_period_ms=ms(np.diff(s)),median_imu_period_ms=ms(np.diff(i)),
       median_nearest_imu_header_ms=ms(nearest),nearest_imu_header_p95_ms=float(np.quantile(nearest,.95)*1e-6),
       median_bag_minus_scan_header_ms=ms(np.array([int(z["bag_ns"])-int(z["header_ns"]) for z in scans])),
       plausible_point_timing_rows=sum(z["status"]=="PLAUSIBLE" for z in scans),
       quarantined_point_timing_rows=sum(z["status"]=="QUARANTINED" for z in scans),
       replay_exact_timestamps=len(reference.intersection(s)),replay_rows=len(reference),
       raw_headers_before_replay=before,raw_headers_after_replay=after,
       note="Header proximity does not certify clock offset or scan anchoring")
    a.output.write_text(json.dumps(timings,indent=2)+"\n")
    print(json.dumps(timings))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("sensor","trajectory","output"):
        p.add_argument(name,type=Path)
    summarize(p.parse_args())
