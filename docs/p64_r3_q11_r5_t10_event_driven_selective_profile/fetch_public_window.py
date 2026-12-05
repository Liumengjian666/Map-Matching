"""Fetch one frozen public IILABS window using original rosbag chunk/index ranges."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import Request, urlopen

import rosbag

URL = ("https://open-datasets.inesctec.pt/Aja94l1j/benchmark/livox_mid-360/"
       "livox_nav_a_omni_2025-02-05-16-30-32.bag")
SIZE = 2_217_148_413
START = 1_738_773_103
END = 1_738_773_115
MAX_FETCH = 130_000_000


def fetch(first, last, handle):
    request = Request(URL, headers={"Range": f"bytes={first}-{last}", "Accept-Encoding": "identity"})
    with urlopen(request, timeout=25) as response:
        expected = f"bytes {first}-{last}/{SIZE}"
        if response.status != 206 or response.headers["Content-Range"] != expected:
            raise ValueError(f"server did not honor requested range: {response.status}")
        remaining = last-first+1
        handle.seek(first)
        digest = hashlib.sha256()
        while remaining:
            data = response.read(min(remaining, 1 << 20))
            if not data:
                raise IOError("truncated HTTP range")
            digest.update(data)
            handle.write(data)
            remaining -= len(data)
    return {"first": first, "last": last, "sha256": digest.hexdigest()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    args.destination.mkdir(parents=True, exist_ok=True)
    sparse = args.destination / "range_backed.bag"
    local_bag = args.destination / "natural_qualification.bag"
    with sparse.open("w+b") as handle:
        handle.truncate(SIZE)
        receipts = [fetch(0, 4095, handle), fetch(SIZE-6_000_000, SIZE-1, handle)]
    with rosbag.Bag(str(sparse), skip_index=True, allow_unindexed=True) as bag:
        chunks = bag._chunks
        positions = [i for i, chunk in enumerate(chunks)
                     if chunk.end_time.to_sec() >= START-1 and chunk.start_time.to_sec() <= END+.2]
        if not positions: raise RuntimeError("frozen window does not intersect bag")
        first = chunks[positions[0]].pos
        stop = chunks[positions[-1]+1].pos
        if stop-first > MAX_FETCH: raise ValueError("requested slice exceeds fixed byte budget")
    with sparse.open("r+b") as handle:
        receipts.append(fetch(first, stop-1, handle))
    with rosbag.Bag(str(sparse), skip_index=True, allow_unindexed=True) as bag, rosbag.Bag(str(local_bag), "w") as cleaned:
        counts = {}
        bag._chunks = [chunk for chunk in bag._chunks if first<=chunk.pos<stop]
        bag._chunk_headers = {}
        for chunk in bag._chunks:
            bag._file.seek(chunk.pos)
            bag._chunk_headers[chunk.pos] = bag._reader.read_chunk_header()
        topics = ["/eve/lidar3d", "/eve/livox/imu"]
        for topic, message, stamp in bag.read_messages(topics=topics):
            if START-1<=stamp.to_sec()<=END:
                cleaned.write(topic,message,stamp)
                counts[topic]=counts.get(topic,0)+1
    (args.destination/"receipt.json").write_text(json.dumps({"url":URL,"start":START,"end":END,
        "ranges":receipts,"counts":counts},indent=2)+"\n")


if __name__=="__main__":
    main()
