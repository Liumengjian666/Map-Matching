"""Keep original LiDAR/IMU messages from a sequential ROS1 v2 bag stream."""
import argparse
import bz2
import io
import json
from pathlib import Path
import struct
import sys

import rosbag
import rospy
from sensor_msgs.msg import Imu, PointCloud2

MAGIC = b"#ROSBAG V2.0\n"
TYPES = {"sensor_msgs/PointCloud2": PointCloud2, "sensor_msgs/Imu": Imu}
UINT = struct.Struct("<I")

def exact(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise EOFError(f"short read: expected {size}, got {len(data)}")
    return data

def fields(data):
    out = {}
    i = 0
    while i < len(data):
        n = UINT.unpack_from(data, i)[0]
        key, value = data[i+4:i+4+n].split(b"=", 1)
        out[key] = value
        i += 4+n
    if i != len(data):
        raise ValueError("invalid ROS header")
    return out

def records(stream):
    while True:
        prefix = stream.read(4)
        if not prefix:
            return
        header = fields(exact(stream, UINT.unpack(prefix)[0]))
        data = exact(stream, UINT.unpack(exact(stream,4))[0])
        yield header, data

def unpack(compression, data):
    if compression == b"none":
        return data
    if compression == b"bz2":
        return bz2.decompress(data)
    if compression == b"lz4":
        import roslz4
        return roslz4.decompress(data)
    raise ValueError(f"unsupported ROS chunk compression {compression!r}")

def messages(stream, topics):
    if exact(stream,len(MAGIC)) != MAGIC:
        raise ValueError("expected ROS bag v2 stream")
    connections = {}
    for header, data in records(stream):
        if header[b"op"] != b"\x05":
            continue
        chunk = unpack(header[b"compression"],data)
        if len(chunk) != UINT.unpack(header[b"size"])[0]:
            raise ValueError("uncompressed chunk size mismatch")
        for rec, raw in records(io.BytesIO(chunk)):
            op = rec[b"op"]
            if op not in (b"\x07", b"\x02"):
                continue
            cid = UINT.unpack(rec[b"conn"])[0]
            if op == b"\x07":
                meta = fields(raw)
                topic = rec[b"topic"].decode()
                dtype = meta[b"type"].decode()
                connections[cid] = (topic, dtype, meta)
                continue
            topic,dtype,meta = connections[cid]
            if topic not in topics or dtype not in TYPES:
                continue
            yield topic, dtype, meta, rec, raw


def keep(stream, output, topics, scan_limit):
    stats = {}
    remaining = scan_limit
    complete = True
    with rosbag.Bag(str(output),"w",compression="lz4") as bag:
        for topic, dtype, meta, rec, raw in messages(stream, topics):
            seconds,nanosecs = struct.unpack("<II",rec[b"time"])
            stamp = rospy.Time(seconds,nanosecs)
            msg = TYPES[dtype]()
            if dtype == "sensor_msgs/PointCloud2" or topic not in stats:
                msg.deserialize(raw)
            item = stats.setdefault(topic,dict(type=dtype,count=0,first_bag_ns=stamp.to_nsec()))
            if "frame" not in item:
                item.update(frame=msg.header.frame_id,first_header_ns=msg.header.stamp.to_nsec())
                if dtype == "sensor_msgs/PointCloud2":
                    item.update(fields=[(f.name,f.offset,f.datatype,f.count) for f in msg.fields],
                                is_bigendian=msg.is_bigendian,width=msg.width,height=msg.height)
            bag.write(topic, (dtype,raw,meta[b"md5sum"].decode(),0,TYPES[dtype]), t=stamp, raw=True)
            item["count"] += 1
            item["last_bag_ns"] = stamp.to_nsec()
            if scan_limit and dtype == "sensor_msgs/PointCloud2":
                remaining -= 1
                if not remaining:
                    complete = False
                    break
    if not stats or any(topic not in stats for topic in topics):
        raise ValueError(f"required topic absent: {sorted(set(topics)-set(stats))}")
    return dict(stream_exhausted=complete,topics=stats)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    p.add_argument("--lidar",default="/os_cloud_node/points")
    p.add_argument("--imu",default="/stim300/imu/data_raw")
    p.add_argument("--limit",type=int,default=0,help="0 consumes full stream")
    p.add_argument("--drain-after-limit",action="store_true",
                   help="drain stdin to EOF after writing the requested LiDAR prefix so an upstream archive extractor can verify the complete member")
    a=p.parse_args()
    temporary=a.out.with_name(a.out.name+".partial")
    if a.out.exists() or temporary.exists() or a.limit < 0 or (a.drain_after_limit and a.limit == 0):
        p.error("choose a new output path and nonnegative scan limit")
    receipt=keep(sys.stdin.buffer,temporary,(a.lidar,a.imu),a.limit)
    if a.drain_after_limit:
        drained=0
        while True:
            block=sys.stdin.buffer.read(8*1024*1024)
            if not block:
                break
            drained+=len(block)
        receipt["source_stream_drained_after_limit"] = True
        receipt["source_bytes_drained_after_limit"] = drained
    else:
        receipt["source_stream_drained_after_limit"] = False
    temporary.rename(a.out)
    print(json.dumps(receipt, indent=2))
