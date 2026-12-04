"""Read the exact LZMA2 member and audit ROS sensor timestamps without writing a bag."""
import argparse
import csv
import io
import json
import lzma
from pathlib import Path

import numpy as np

from filter_raw_rosbag import TYPES,messages


LIDAR="/os_cloud_node/points"
IMU="/stim300/imu/data_raw"


class BoundedMember(io.RawIOBase):
    def __init__(self,file,start,end):
        self.file=file
        self.remaining=end-start
        file.seek(start)
        self.bytes_read=0

    def readable(self):
        return True

    def readinto(self,buf):
        count=min(len(buf),self.remaining)
        got=self.file.readinto(memoryview(buf)[:count])
        self.remaining-=got
        self.bytes_read+=got
        return got


def timestamp(message):
    return int(message.header.stamp.secs)*10**9+int(message.header.stamp.nsecs)


def decode(t):
    """Hypothesis from T1, checked against observed ROS scan period."""
    dt=np.diff(t.astype(np.int64),axis=-1)
    jumps=dt>100000000
    repaired=t.astype(np.int64)-950000000*np.pad(np.cumsum(jumps,axis=-1),((0,0),(1,0)))
    return repaired,jumps


def audit(args):
    extent=json.loads(args.archive_contract.read_text())
    args.output.mkdir(parents=True,exist_ok=True)
    seen={}
    with args.archive.open("rb") as raw, (args.output/"imu.csv").open("w") as imuf, (args.output/"scan_time.csv").open("w") as scanf:
        imu_writer=csv.writer(imuf,lineterminator="\n")
        imu_writer.writerow(("ns","wx","wy","wz","ax","ay","az"))
        scan_writer=csv.writer(scanf,lineterminator="\n")
        scan_writer.writerow(("frame","header_ns","bag_ns","dt_header_ms","point_span_ms","jumps_first_row",
                              "monotone_all_rows","row_times_equal","fields","status"))
        bounded=BoundedMember(raw,extent["packed_from"],extent["packed_to_exclusive"])
        previous=None
        frame=-1
        with lzma.LZMAFile(io.BufferedReader(bounded),format=lzma.FORMAT_RAW,
                          filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as source:
            for topic,dtype,_,record,payload in messages(source,(LIDAR,IMU)):
                msg=TYPES[dtype]().deserialize(payload)
                seen[topic]=seen.get(topic,0)+1
                ns=timestamp(msg)
                if topic==IMU:
                    w=msg.angular_velocity
                    a=msg.linear_acceleration
                    imu_writer.writerow((ns,w.x,w.y,w.z,a.x,a.y,a.z))
                    continue
                frame+=1
                fields={f.name:f for f in msg.fields}
                raw_t=np.ndarray((msg.height,msg.width),dtype=">u4" if msg.is_bigendian else "<u4",
                                 buffer=msg.data,offset=fields["t"].offset,strides=(msg.row_step,msg.point_step))
                t,jumps=decode(raw_t)
                span=np.ptp(t)/1e6
                monotone=bool(np.all(np.diff(t,axis=1)>=0))
                rows_equal=bool(np.all(t==t[0]))
                period=(ns-previous)/1e6 if previous is not None else ""
                previous=ns
                bag=np.frombuffer(record[b"time"],"<u4")
                scan_writer.writerow((frame,ns,int(bag[0])*10**9+int(bag[1]),period,span,
                    int(jumps[0].sum()),monotone,rows_equal,
                    ";".join(f"{v.name}:{v.datatype}:{v.offset}" for v in msg.fields) if frame==0 else "",
                    "PLAUSIBLE" if 90<span<110 and monotone else "QUARANTINED"))
                if frame%100==0:
                    imuf.flush()
                    scanf.flush()
                    print("audited",frame,"packed bytes",bounded.bytes_read,flush=True)
    summary=dict(messages=seen,compressed_bytes=bounded.bytes_read,exhausted=bounded.remaining==0,
                 clean_ros_parser_eof=True)
    (args.output/"stream_result.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(summary,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("archive","archive_contract","output"):
        p.add_argument(name,type=Path)
    audit(p.parse_args())
