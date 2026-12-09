#!/usr/bin/env python3
"""Resumable, size/ETag-checked Boreas object fetch using bounded HTTP ranges.

The ordinary full-object endpoint has intermittently closed responses after
about 1.2 MB in this environment. This recovery path stores each verified
range before requesting the next one, so a short read does not discard the
already received part of a multi-megabyte scan.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import csv
import hashlib
import os
from pathlib import Path
import threading
import time

import requests

BASE = "https://boreas.s3.amazonaws.com"
CHUNK_BYTES = 1_000_000


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("cache", type=Path)
    parser.add_argument("--workers", type=int, default=32)
    parser.add_argument("--only-stamp", type=int)
    args = parser.parse_args()
    if args.workers < 1 or args.workers > 64:
        parser.error("--workers must be between 1 and 64")

    manifest = args.cache / "objects.tsv"
    rows = []
    with manifest.open(newline="") as stream:
        for seq, stamp, key, size, etag in csv.reader(stream, delimiter="\t"):
            if args.only_stamp is None or int(stamp) == args.only_stamp:
                rows.append((seq, int(stamp), key, int(size), etag))

    local = threading.local()

    def get_session() -> requests.Session:
        if not hasattr(local, "session"):
            local.session = requests.Session()
        return local.session

    def fetch(row: tuple[str, int, str, int, str]) -> tuple[str, int, int]:
        seq, stamp, key, size, etag = row
        dest = args.cache / seq / f"{stamp}.bin"
        dest.parent.mkdir(parents=True, exist_ok=True)
        if dest.is_file() and dest.stat().st_size == size:
            return key, 0, 0

        partial = dest.with_suffix(dest.suffix + ".range.partial")
        if partial.exists() and partial.stat().st_size > size:
            partial.unlink()
        offset = partial.stat().st_size if partial.exists() else 0
        transferred = 0
        session = get_session()

        while offset < size:
            end = min(offset + CHUNK_BYTES, size) - 1
            expected_len = end - offset + 1
            headers = {
                "Range": f"bytes={offset}-{end}",
                "Accept-Encoding": "identity",
            }
            last_error: Exception | None = None
            for attempt in range(5):
                try:
                    with session.get(
                        f"{BASE}/{key}",
                        headers=headers,
                        timeout=(12, 70),
                    ) as response:
                        response.raise_for_status()
                        if response.status_code != 206:
                            raise IOError(f"range status {response.status_code}")
                        if response.headers.get("ETag", "").strip('"') != etag:
                            raise IOError("ETag mismatch")
                        expected_range = f"bytes {offset}-{end}/{size}"
                        if response.headers.get("Content-Range") != expected_range:
                            raise IOError(
                                f"Content-Range mismatch: {response.headers.get('Content-Range')}"
                            )
                        block = response.content
                    if len(block) != expected_len:
                        raise IOError(
                            f"range length mismatch: got {len(block)}, expected {expected_len}"
                        )
                    with partial.open("ab") as stream:
                        stream.write(block)
                        stream.flush()
                        os.fsync(stream.fileno())
                    offset += len(block)
                    transferred += len(block)
                    last_error = None
                    break
                except (OSError, requests.RequestException) as exc:
                    last_error = exc
                    if attempt < 4:
                        time.sleep(attempt + 1)
            if last_error is not None:
                raise RuntimeError(f"{key} range {offset}-{end}: {last_error}")

        if partial.stat().st_size != size:
            raise IOError(f"final length mismatch for {key}")
        if "-" not in etag and hashlib.md5(partial.read_bytes()).hexdigest() != etag:
            raise IOError(f"final MD5 mismatch for {key}")
        if dest.is_file() and dest.stat().st_size == size:
            partial.unlink()
        else:
            os.replace(partial, dest)
        return key, transferred, 1

    pending = []
    for row in rows:
        dest = args.cache / row[0] / f"{row[1]}.bin"
        if not dest.is_file() or dest.stat().st_size != row[3]:
            pending.append(row)
    print(
        f"MANIFEST_ROWS {len(rows)} PENDING {len(pending)} "
        f"WORKERS {args.workers} CHUNK_BYTES {CHUNK_BYTES}",
        flush=True,
    )
    failures: list[str] = []
    transferred = 0
    completed = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(fetch, row): row for row in pending}
        for future in concurrent.futures.as_completed(futures):
            try:
                _, size, _ = future.result()
                transferred += size
            except Exception as exc:  # preserve failures and continue other objects
                row = futures[future]
                failures.append(row[2])
                print(f"ERROR {row[2]} {exc}", flush=True)
            completed += 1
            if completed % 100 == 0 or completed == len(pending):
                print(
                    f"PROGRESS {completed} {len(pending)} {transferred}",
                    flush=True,
                )
    if failures:
        raise SystemExit(f"{len(failures)} range-fetch objects remain incomplete")
    print(f"COMPLETE {len(pending)} objects {transferred} bytes", flush=True)


if __name__ == "__main__":
    main()
