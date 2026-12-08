#!/usr/bin/env python3
"""Download a public range-capable bag with byte-verified resumable intervals."""
import argparse
import concurrent.futures
import hashlib
from pathlib import Path
import shutil
import time

import requests

CHUNK = 128 * 1024**2


def fetch(url, destination, size, workers):
    if destination.exists():
        with destination.open("rb") as file:
            if destination.stat().st_size == size and file.read(13) == b"#ROSBAG V2.0\n":
                return
        raise RuntimeError(f"Existing incompatible output {destination}")
    fragments = destination.with_suffix(".ranges")
    fragments.mkdir(exist_ok=True)

    def interval(start):
        end=min(start+CHUNK,size)-1
        target=fragments/str(start)
        for attempt in range(4):
            current=target.stat().st_size if target.exists() else 0
            if current==end-start+1:
                return target
            first=start+current
            try:
                with requests.get(url,headers={"Range":f"bytes={first}-{end}","Accept-Encoding":"identity"},
                                  stream=True,timeout=(15,45)) as response:
                    expected=f"bytes {first}-{end}/{size}"
                    if response.status_code!=206 or response.headers.get("Content-Range")!=expected:
                        raise ValueError(f"Expected {expected}, HTTP {response.status_code}, got {response.headers.get('Content-Range')}")
                    with target.open("ab") as file:
                        for data in response.iter_content(1024**2):
                            file.write(data)
                if target.stat().st_size==end-start+1:
                    print(f"{destination.name} verified {start}-{end}",flush=True)
                    return target
            except (ValueError, requests.RequestException, OSError) as error:
                print(f"{destination.name} interval {start} attempt {attempt+1}: {error}",flush=True)
                time.sleep(2+attempt)
        raise RuntimeError(f"Public range unavailable for {start}-{end}")

    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        parts=list(pool.map(interval,range(0,size,CHUNK)))
    merged=destination.with_suffix(".assembling")
    with merged.open("wb") as output:
        for part in parts:
            with part.open("rb") as file:
                shutil.copyfileobj(file,output,2*1024**2)
    with merged.open("rb") as file:
        if merged.stat().st_size!=size or file.read(13)!=b"#ROSBAG V2.0\n":
            raise ValueError("Wrong byte count or bag header")
    merged.replace(destination)
    sha=hashlib.sha256()
    with destination.open("rb") as file:
        for block in iter(lambda: file.read(2*1024**2),b""):
            sha.update(block)
    destination.with_suffix(".sha256").write_text(sha.hexdigest()+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("url")
    p.add_argument("file", type=Path)
    p.add_argument("size", type=int)
    p.add_argument("--workers", type=int, default=12)
    args=p.parse_args()
    fetch(args.url,args.file,args.size,args.workers)
