"""Extract measured returns, time and rotation/lever-arm deskewed origins from Exp18."""
import argparse
from pathlib import Path
import sys

import numpy as np

from inherited import Q10, R1, CONFIG

sys.path.insert(0,str(Q10/"docs/p64_r3_q10_public_mechanism_validation"))
from prepare_exp18 import decode, deskew
import json
import rosbag


def extract(out):
    out.mkdir(exist_ok=True,parents=True)
    prepared = R1/"qualified/input_full"
    stamps_by_index = [int(line.split()[0]) for line in (prepared/"scans.tsv").read_text().splitlines()]
    requested = [55]+CONFIG["heldout_hilti_frames"]
    want = {stamps_by_index[f]:f for f in requested}
    t_il = np.array(json.loads((prepared/"input_summary.json").read_text())["T_I_L"])
    clouds, stamps, gyro = {}, [], []
    with rosbag.Bag(str(Q10/"run/assets/exp18_corridor_lower_gallery_2.bag")) as bag:
        for topic,msg,_ in bag.read_messages(topics=["/hesai/pandar","/alphasense/imu"]):
            ns = msg.header.stamp.to_nsec()
            if topic=="/hesai/pandar" and ns in want:
                p, t, _ = decode(msg)
                p, t = p.astype(float), t.astype(np.int64)
                r = np.linalg.norm(p,axis=1)
                keep = r<=12.
                clouds[ns]=(p[keep],t[keep],r[keep])
            elif topic=="/alphasense/imu":
                if ns>=min(want)-200_000_000:
                    stamps.append(ns)
                    g=msg.angular_velocity
                    gyro.append([g.x,g.y,g.z])
                if ns>max(want)+130_000_000:
                    break
    assert clouds.keys()==want.keys()
    for ns,(p,t,r) in clouds.items():
        stamps_, gyro_ = np.asarray(stamps),np.asarray(gyro)
        origin=deskew(np.zeros_like(p),t,ns,stamps_,gyro_,t_il)
        end=deskew(p,t,ns,stamps_,gyro_,t_il)
        direction=(end-origin)/r[:,None]
        assert np.max(abs(np.linalg.norm(direction,axis=1)-1)) < 1e-7
        np.savez_compressed(out/f"Hilti_{want[ns]}.npz",timestamp_ns=t,raw_range_m=r,
                            end=end,origin=origin,direction=direction,scan_ns=ns)


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    extract(p.parse_args().out)
