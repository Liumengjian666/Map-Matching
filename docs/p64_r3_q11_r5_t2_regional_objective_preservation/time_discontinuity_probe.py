"""Inspect raw UINT32 column jumps at earlier published scan ordinals."""
import argparse
import io
import json
import lzma
from pathlib import Path

import numpy as np

from audit_sensor_stream import BoundedMember,LIDAR,timestamp
from filter_raw_rosbag import TYPES,messages
from fixture import write


def balanced_offsets(step):
    repaired=step.astype(float)
    known=np.abs(step-950000000)<1000000
    repaired[known]-=950000000
    large=np.flatnonzero((abs(step)>1000000)&~known)
    if len(large)!=2:
        return repaired, len(large)==0
    first,last=large
    common=(step[first]+step[last])/2
    if step[first]<=0 or step[last]>=0 or not 0<common<100000 or last-first>128:
        return repaired,False
    # Correct a balanced block offset while preserving the measured pair sum.
    repaired[first]=repaired[last]=common
    return repaired,True


def run(a):
    c=json.loads(a.extent.read_text())
    rows=[]
    diagnostic=[]
    with a.archive.open("rb") as file:
        f=BoundedMember(file,c["packed_from"],c["packed_to_exclusive"])
        with lzma.LZMAFile(io.BufferedReader(f),format=lzma.FORMAT_RAW,
                          filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as data:
            for i,(_,dtype,_,_,raw) in enumerate(messages(data,(LIDAR,))):
                if i not in a.frames:
                    continue
                msg=TYPES[dtype]().deserialize(raw)
                t_field=next(f for f in msg.fields if f.name=="t")
                t=np.ndarray(msg.width,dtype=">u4" if msg.is_bigendian else "<u4",
                             buffer=msg.data,offset=t_field.offset,strides=(msg.point_step,)).astype(np.int64)
                step=np.diff(t)
                corrected,verified=balanced_offsets(step)
                diagnostic.append(dict(raw_frame=i,stamp_ns=timestamp(msg),paired_rule_applicable=verified,
                     all_corrected_steps_positive=bool(np.all(corrected>0)),corrected_span_ms=corrected.sum()/1e6,
                     corrected_min_step=corrected.min(),corrected_max_step=corrected.max(),
                     scope="LOCAL_HYPOTHESIS_NOT_CLOCK_CALIBRATION"))
                keep=np.flatnonzero(abs(step)>1000000)
                for k in keep:
                    rows.append(dict(raw_frame=i,stamp_ns=timestamp(msg),column_before=int(k),
                        t_before=t[k],t_after=t[k+1],raw_delta=step[k],median_raw_local_step=np.median(step),
                        modulo_950ms=((step[k]+475000000)%950000000)-475000000,
                        modulo_uint32=((step[k]+2**31)%2**32)-2**31))
                if i==max(a.frames):
                    break
    write(a.output,rows)
    write(a.output.with_name("TIMING_PAIR_OFFSET_DIAGNOSTIC.csv"),diagnostic)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("archive","extent","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frames",nargs="+",type=int)
    run(p.parse_args())
