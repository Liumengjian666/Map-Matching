"""Materialize a shared pose seed at the predetermined static-prefix boundary."""
import json
from pathlib import Path
import sys
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

src, ref, manifest, out = map(Path, sys.argv[1:])
out.mkdir(parents=True, exist_ok=True)
receipt = json.loads((src / 'sensor_receipt.json').read_text())
frame = json.loads(manifest.read_text())
stamp = receipt['bootstrap_scan']
rows = []
with rosbag.Bag(str(ref)) as bag:
    for _, m, _ in bag.read_messages(topics=['/natnet_ros/eve/pose']):
        assert m.header.frame_id == 'world'
        p, q = m.pose.position, m.pose.orientation
        rows.append((m.header.stamp.to_nsec(), [p.x,p.y,p.z], [q.x,q.y,q.z,q.w]))
ts, p, q = zip(*rows)
i = int(np.searchsorted(ts, stamp, side='right') - 1)
assert i >= 0 and stamp - ts[i] <= 20_000_000
truth = np.eye(4)
truth[:3,:3] = Rotation.from_quat(q[i]).as_matrix()
truth[:3,3] = p[i]
pose = np.array(frame['T_map_world']) @ truth @ np.array(frame['T_base_lidar'])
anchor = np.r_[pose[:3,3], 0., Rotation.from_matrix(pose[:3,:3]).as_quat()]
for name, span in [('short', 20_000_000_000), ('full', None)]:
    directory = out / name
    directory.mkdir()
    np.savetxt(directory / 'anchor.tsv', [anchor], fmt='%.17g')
    lines = []
    for line in (src / 'scans.tsv').read_text().splitlines():
        t, cloud = line.split()
        if span is not None and int(t) - receipt['first_test_scan'] >= span:
            break
        (directory / cloud).symlink_to(src / cloud)
        lines.append(line)
    last = int(lines[-1].split()[0])
    (directory / 'imu.tsv').write_text(''.join(
        line for line in (src / 'imu.tsv').open() if int(line.split()[0]) <= last
    ))
    (directory / 'scans.tsv').write_text('\n'.join(lines)+'\n')
np.savez(out/'offline_reference.npz', stamps=ts, p=p, q=q,
         map_world=frame['T_map_world'], base_lidar=frame['T_base_lidar'])
print(json.dumps(dict(boundary_ns=stamp, measured_ns=ts[i], lag_ms=(stamp-ts[i])/1e6, p=anchor[:3].tolist(), q=anchor[4:].tolist())))
