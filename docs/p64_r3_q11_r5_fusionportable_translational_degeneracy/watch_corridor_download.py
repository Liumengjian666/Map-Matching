#!/usr/bin/env python3
"""Watch Downloads for the official corridor archive, then make an indexed 110-scan ROS bag.

This does not delete or move source files. It ignores sparse research metadata and only
accepts a completed, non-temporary file with the expected official size and 7z header.
"""
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time


DOWNLOADS = Path("/home/jian/下载")
SEARCH_ROOTS = [
    DOWNLOADS,
    Path("/media/jian"),
    Path("/mnt/usb_dataset_ntfs"),
    Path("/mnt/usb_ubuntu2004"),
    Path("/run/media/jian"),
]
WORKSPACE = Path("/home/jian/p64_r3_q11_r5_ws")
DOCS = WORKSPACE / "docs/p64_r3_q11_r5_fusionportable_translational_degeneracy"
LOG = WORKSPACE / "run/watch/corridor_bag_prep.log"
MAP_LOG = WORKSPACE / "run/watch/corridor_map_member.log"
MAP_RECEIPT = WORKSPACE / "run/watch/corridor_map_member.json"
EXPECTED_ARCHIVE_BYTES = 32_244_197_311
EXPECTED_MAP_ARCHIVE_BYTES = 13_118_034_723
ARCHIVE_MEMBER = "20220216_corridor_day/20220216_corridor_day.bag"
MAP_MEMBER = "20220222_corridor/merged_scan.pcd"
TRANSFORM_MEMBER = "20220222_corridor/transformation.yaml"
SEVEN_ZIP = "/tmp/p7zip-local/root/usr/lib/p7zip/7z"
MIN_FREE_BYTES = 200_000_000_000


def archive_total(path: Path):
    try:
        with path.open("rb") as f:
            h = f.read(32)
        if len(h) != 32 or h[:6] != b"7z\xbc\xaf\x27\x1c":
            return None
        start_crc = struct.unpack_from("<I", h, 8)[0]
        if start_crc != zlib_crc32(h[12:32]):
            return None
        next_offset, next_size = struct.unpack_from("<QQ", h, 12)
        return 32 + next_offset + next_size
    except (OSError, struct.error):
        return None


def zlib_crc32(data):
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF


def candidate_files():
    """Inspect roots and one mount-directory level without walking dataset trees."""
    seen = set()
    for root in SEARCH_ROOTS:
        if not root.is_dir():
            continue
        try:
            children = list(root.iterdir())
        except OSError:
            continue
        for child in children:
            if child.is_file():
                paths = [child]
            elif child.is_dir() and root in (Path("/media/jian"), Path("/run/media/jian")):
                try:
                    paths = [p for p in child.iterdir() if p.is_file()]
                except OSError:
                    paths = []
            else:
                paths = []
            for path in paths:
                key = str(path.resolve())
                if key not in seen:
                    seen.add(key)
                    yield path


def complete_archives(expected_bytes):
    candidates = []
    for p in candidate_files():
        if not p.is_file() or p.name.endswith(".crdownload") or p.suffix.lower() != ".7z":
            continue
        try:
            size = p.stat().st_size
            allocated = p.stat().st_blocks * 512
        except OSError:
            continue
        if size != expected_bytes or allocated < expected_bytes * 0.90:
            continue
        if archive_total(p) == expected_bytes:
            candidates.append(p)
    return candidates


def complete_archive(expected_bytes):
    candidates = complete_archives(expected_bytes)
    return candidates[0] if len(candidates) == 1 else None


def target_archives():
    return complete_archives(EXPECTED_ARCHIVE_BYTES)


def target_map_archive():
    return complete_archive(EXPECTED_MAP_ARCHIVE_BYTES)


def validate_map_member(archive):
    if MAP_RECEIPT.exists():
        return
    MAP_LOG.parent.mkdir(parents=True, exist_ok=True)
    transform = WORKSPACE / "run/assets/leica/20220222_corridor/transformation.yaml"
    temp = transform.with_name(transform.name + ".partial")
    if temp.exists():
        raise FileExistsError(f"refusing to overwrite {temp}")
    print(f"Complete map archive found: {archive}; checking merged map and transformation members", flush=True)
    with MAP_LOG.open("ab", buffering=0) as log:
        test = subprocess.run([SEVEN_ZIP, "t", str(archive), MAP_MEMBER, TRANSFORM_MEMBER],
                              stdout=log, stderr=log).returncode
        if test:
            raise RuntimeError(f"selected map member CRC check failed with code {test}; see {MAP_LOG}")
        transform.parent.mkdir(parents=True, exist_ok=True)
        with temp.open("wb") as out:
            extract = subprocess.run([SEVEN_ZIP, "x", "-so", str(archive), TRANSFORM_MEMBER],
                                     stdout=out, stderr=log).returncode
        if extract or temp.stat().st_size != 15_978:
            raise RuntimeError(f"transformation extraction failed or size mismatch; see {MAP_LOG}")
        temp.rename(transform)
        import json
        receipt = {"archive": str(archive), "archive_bytes": archive.stat().st_size,
                   "selected_members_crc_verified": [MAP_MEMBER, TRANSFORM_MEMBER],
                   "transformation_path": str(transform), "transformation_bytes": transform.stat().st_size}
        MAP_RECEIPT.write_text(json.dumps(receipt, indent=2) + "\n")
    print(f"Map member validation complete; transformation={transform}", flush=True)


def report_progress():
    rows = []
    for p in candidate_files():
        if not p.name.endswith(".crdownload"):
            continue
        total = archive_total(p)
        if total:
            received = p.stat().st_size
            rows.append(f"{p.name}: {received}/{total} ({100*received/total:.1f}%)")
    print(" | ".join(rows) if rows else "No active 7z .crdownload files", flush=True)


def prepare(archive: Path):
    output = archive.parent / "corridor_day_110.bag"
    free = shutil.disk_usage(archive.parent).free
    if free < MIN_FREE_BYTES:
        raise RuntimeError(
            f"source volume has {free:,} free bytes, below the 200 GB reserve; "
            f"not writing extracted data beside {archive}"
        )
    if output.exists() or output.with_name(output.name + ".partial").exists():
        raise FileExistsError(f"refusing to overwrite {output} or its partial output")
    output.parent.mkdir(parents=True, exist_ok=True)
    LOG.parent.mkdir(parents=True, exist_ok=True)
    shell = (
        "source /opt/ros/noetic/setup.bash && exec python3 "
        f"{DOCS / 'filter_raw_rosbag.py'} {output} --limit 110 --drain-after-limit"
    )
    command = [SEVEN_ZIP, "x", "-so", str(archive), ARCHIVE_MEMBER]
    print(f"Target archive complete: {archive}", flush=True)
    print(f"Starting full-stream verification and 110-scan extraction to {output}; log={LOG}", flush=True)
    with LOG.open("ab", buffering=0) as log:
        log.write((f"\nsource={archive}\ncommand={command!r}\n").encode())
        seven = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=log)
        try:
            filt = subprocess.Popen(["bash", "-lc", shell], stdin=seven.stdout,
                                    stdout=log, stderr=log)
        finally:
            if seven.stdout:
                seven.stdout.close()
        filter_rc = filt.wait()
        seven_rc = seven.wait()
        log.write(f"filter_rc={filter_rc} sevenzip_rc={seven_rc}\n".encode())
    if seven_rc != 0 or filter_rc != 0 or not output.is_file():
        raise RuntimeError(f"archive extraction failed: 7z={seven_rc}, filter={filter_rc}; inspect {LOG}")
    print(f"110-scan bag ready: {output} ({output.stat().st_size} bytes)", flush=True)
    inspect = (
        "source /opt/ros/noetic/setup.bash && rosbag info "
        f"{output} && python3 {DOCS / 'inspect_bag.py'} {output} --frames 110"
    )
    with LOG.open("ab", buffering=0) as log:
        rc = subprocess.run(["bash", "-lc", inspect], stdout=log, stderr=log).returncode
    if rc:
        raise RuntimeError(f"bag inspection failed with code {rc}; inspect {LOG}")
    print(f"Bag inspection complete; see {LOG}", flush=True)


def main():
    print(f"Watching {', '.join(map(str, SEARCH_ROOTS))} for the official {EXPECTED_ARCHIVE_BYTES}-byte corridor bag archive", flush=True)
    while True:
        map_archive = target_map_archive()
        if map_archive and not MAP_RECEIPT.exists():
            try:
                validate_map_member(map_archive)
            except Exception as e:
                print(f"map validation stopped: {e}", file=sys.stderr, flush=True)
        candidates = target_archives()
        eligible = [p for p in candidates if shutil.disk_usage(p.parent).free >= MIN_FREE_BYTES]
        if eligible:
            # Prefer the volume with the most free space, so a USB copy wins over
            # a complete archive left in Downloads on the nearly full system disk.
            candidate = max(eligible, key=lambda p: shutil.disk_usage(p.parent).free)
            prepare(candidate)
            return
        if candidates:
            detail = "; ".join(
                f"{p}: {shutil.disk_usage(p.parent).free:,} bytes free" for p in candidates
            )
            print(f"Complete bag found, waiting for a source volume with 200 GB free: {detail}", flush=True)
        report_progress()
        time.sleep(30)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("monitor stopped by operator", flush=True)
        sys.exit(130)
    except Exception as e:
        print(f"monitor stopped: {e}", file=sys.stderr, flush=True)
        sys.exit(1)
