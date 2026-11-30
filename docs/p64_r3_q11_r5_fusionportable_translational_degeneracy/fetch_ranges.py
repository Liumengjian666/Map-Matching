"""Download public archive ranges, retaining verified byte coverage."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from threading import Event
import time
import requests

FILES = {
    "bag": ("1RI3nHok-IEvqRF2XHk8P6-3A1-YdPe0Z", 32244197311),
    "map": ("1JHQahl4jgcTUADRGBMJPgNRbZn4m8CrO", 13118034723),
}
BASE = "https://drive.usercontent.google.com/download"

def download(key, path, ranges, workers):
    file_id, total = FILES[key]
    path.parent.mkdir(parents=True, exist_ok=True)
    done = path.with_name(path.name + ".ranges")
    done.mkdir(exist_ok=True)
    quota = Event()
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o644)
    os.ftruncate(fd, total)
    def task(span):
        start, stop = span
        receipt = done / f"{start}-{stop}"
        if receipt.exists() or quota.is_set():
            return
        for attempt in range(4):
            if quota.is_set():
                return
            try:
                with requests.get(BASE, params={"id":file_id,"export":"download","confirm":"t","part":str(start)},
                                  headers={"Range": f"bytes={start}-{stop-1}"}, timeout=(15,90), stream=True) as r:
                    if "text/html" in r.headers.get("Content-Type",""):
                        sample = next(r.iter_content(8192), b"")
                        if b"Quota exceeded" in sample:
                            quota.set()
                            print(key,start,stop,"DRIVE_QUOTA_EXCEEDED",flush=True)
                            return
                    if r.status_code != 206 or r.headers.get("Content-Range") != f"bytes {start}-{stop-1}/{total}":
                        raise RuntimeError(f"HTTP {r.status_code} {r.headers.get('Content-Range')}")
                    data = r.content
                    if len(data) != stop-start or os.pwrite(fd,data,start) != len(data):
                        raise OSError("incomplete range")
                receipt.touch()
                print(key,start,stop,flush=True)
                return
            except (OSError, RuntimeError, requests.RequestException) as ex:
                print(key,start,stop,attempt+1,ex,flush=True)
                if attempt == 3:
                    raise
                time.sleep(1+attempt)
    try:
        with ThreadPoolExecutor(workers) as pool:
            list(pool.map(task, ranges))
        if quota.is_set():
            raise RuntimeError("Google Drive download quota exceeded. Preserve verified ranges and resume later.")
    finally:
        os.close(fd)

if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("key",choices=FILES)
    p.add_argument("path",type=Path)
    p.add_argument("interval",nargs="+",help="half-open START:STOP byte ranges")
    p.add_argument("--workers",type=int,default=6)
    args=p.parse_args()
    jobs=[]
    chunk=8*1024**2
    for interval in args.interval:
        start,stop=map(int,interval.split(":"))
        if not 0 <= start < stop <= FILES[args.key][1]:
            p.error(f"invalid range {interval}")
        jobs.extend((at,min(at+chunk,stop)) for at in range(start,stop,chunk))
    download(args.key,args.path,jobs,args.workers)
