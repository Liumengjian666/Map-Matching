#!/usr/bin/env python3
"""Read a public Google Drive 7z archive by HTTP ranges and keep a ROS bag prefix.

This avoids retaining the complete compressed archive or expanded ROS bag on
the local disk. It uses the publicly provided Drive download confirmation form
and does not bypass quota, authentication, or sharing controls.
"""

from __future__ import annotations

import argparse
import ctypes as C
import ctypes.util
from html.parser import HTMLParser
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from urllib.parse import urljoin

import requests


class DriveFormParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.form_action = None
        self.inputs = []
        self.in_form = False

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "form" and self.form_action is None:
            self.in_form = True
            self.form_action = attrs.get("action")
        elif tag == "input" and self.in_form and attrs.get("type") == "hidden":
            if attrs.get("name"):
                self.inputs.append((attrs["name"], attrs.get("value", "")))

    def handle_endtag(self, tag):
        if tag == "form":
            self.in_form = False


class DriveRangeFile:
    def __init__(self, file_id: str, proxy: str, expected_size: int, block_size: int):
        self.file_id = file_id
        self.expected_size = expected_size
        self.block_size = block_size
        self.pos = 0
        self.buffer_start = -1
        self.buffer = b""
        self.bytes_fetched = 0
        self.next_report = 256 * 1024 * 1024
        self.started = time.monotonic()
        self.error = None
        self.session = requests.Session()
        self.session.trust_env = False
        self.session.proxies = {"http": proxy, "https": proxy}
        self.headers = {"User-Agent": "Mozilla/5.0"}
        self.url = self._authorize_public_download()

    def _authorize_public_download(self) -> str:
        initial = f"https://drive.google.com/uc?export=download&id={self.file_id}"
        response = self.session.get(initial, headers=self.headers, timeout=(15, 60))
        if response.status_code != 200:
            raise RuntimeError(f"Drive confirmation page returned HTTP {response.status_code}")
        if response.headers.get("Content-Type", "").startswith("application/octet-stream"):
            candidate = response.url
            response.close()
            return candidate
        parser = DriveFormParser()
        parser.feed(response.text)
        action = urljoin(response.url, parser.form_action or "")
        params = dict(parser.inputs)
        response.close()
        if not action.startswith("https://drive.usercontent.google.com/"):
            raise RuntimeError("Drive returned no standard public download confirmation form")
        if params.get("id") != self.file_id or params.get("export") != "download":
            raise RuntimeError("Drive confirmation form did not identify the requested file")

        response = self.session.get(
            action,
            params=params,
            headers={**self.headers, "Range": "bytes=0-65535"},
            stream=True,
            allow_redirects=True,
            timeout=(15, 60),
        )
        content_range = response.headers.get("Content-Range", "")
        match = re.fullmatch(r"bytes 0-\d+/(\d+)", content_range)
        if response.status_code != 206 or not match:
            status = response.status_code
            response.close()
            raise RuntimeError(
                f"Drive range access returned HTTP {status} and Content-Range {content_range!r}; "
                "stopping without downloading an unbounded response"
            )
        actual_size = int(match.group(1))
        first = next(response.iter_content(64 * 1024), b"")
        response.close()
        if not first.startswith(b"7z\xbc\xaf\x27\x1c"):
            raise RuntimeError("Drive item is not the expected 7z archive")
        if actual_size != self.expected_size:
            raise RuntimeError(
                f"public archive size {actual_size} does not match expected {self.expected_size}"
            )
        self.url = response.url
        return self.url

    def _fetch(self, start: int) -> bytes:
        end = min(self.expected_size - 1, start + self.block_size - 1)
        response = self.session.get(
            self.url,
            headers={**self.headers, "Range": f"bytes={start}-{end}"},
            stream=True,
            allow_redirects=True,
            timeout=(15, 90),
        )
        content_range = response.headers.get("Content-Range", "")
        match = re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)", content_range)
        if response.status_code != 206 or not match:
            status = response.status_code
            response.close()
            raise RuntimeError(
                f"Drive range read returned HTTP {status} and Content-Range {content_range!r}"
            )
        got_start, got_end, total = map(int, match.groups())
        if (got_start, got_end, total) != (start, end, self.expected_size):
            response.close()
            raise RuntimeError(f"Drive returned unexpected range {content_range!r}")
        chunks = []
        received = 0
        for chunk in response.iter_content(1024 * 1024):
            if chunk:
                chunks.append(chunk)
                received += len(chunk)
        response.close()
        if received != end - start + 1:
            raise RuntimeError(f"short Drive range read: expected {end-start+1}, got {received}")
        self.bytes_fetched += received
        while self.bytes_fetched >= self.next_report:
            elapsed = max(time.monotonic() - self.started, 1e-6)
            print(
                f"range input {self.bytes_fetched:,} bytes; "
                f"wall rate {self.bytes_fetched / elapsed / 1e6:.2f} MB/s",
                file=sys.stderr,
                flush=True,
            )
            self.next_report += 256 * 1024 * 1024
        return b"".join(chunks)

    def read_block(self) -> bytes:
        if self.pos >= self.expected_size:
            return b""
        if not (self.buffer_start <= self.pos < self.buffer_start + len(self.buffer)):
            self.buffer_start = self.pos
            self.buffer = self._fetch(self.pos)
        offset = self.pos - self.buffer_start
        data = self.buffer[offset:]
        self.pos += len(data)
        return data

    def seek(self, offset: int, whence: int) -> int:
        if whence == os.SEEK_SET:
            new_pos = offset
        elif whence == os.SEEK_CUR:
            new_pos = self.pos + offset
        elif whence == os.SEEK_END:
            new_pos = self.expected_size + offset
        else:
            return -1
        if new_pos < 0 or new_pos > self.expected_size:
            return -1
        self.pos = new_pos
        return self.pos


class SevenZipReader:
    ARCHIVE_OK = 0
    ARCHIVE_EOF = 1

    def __init__(self, source: DriveRangeFile):
        library = ctypes.util.find_library("archive")
        if not library:
            raise RuntimeError("libarchive is required")
        self.lib = C.CDLL(library)
        self.source = source
        self.current_buffer = None
        self._declare()
        self.archive = self.lib.archive_read_new()
        if not self.archive:
            raise RuntimeError("archive_read_new failed")
        self.lib.archive_read_support_filter_all(self.archive)
        self.lib.archive_read_support_format_7zip(self.archive)

        @C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_void_p)
        def open_cb(_archive, _data):
            return self.ARCHIVE_OK

        @C.CFUNCTYPE(C.c_ssize_t, C.c_void_p, C.c_void_p, C.POINTER(C.c_void_p))
        def read_cb(_archive, _data, out_buffer):
            try:
                block = self.source.read_block()
                if not block:
                    out_buffer[0] = None
                    return 0
                self.current_buffer = C.create_string_buffer(block)
                out_buffer[0] = C.cast(self.current_buffer, C.c_void_p)
                return len(block)
            except Exception as error:
                self.source.error = error
                out_buffer[0] = None
                return -1

        @C.CFUNCTYPE(C.c_longlong, C.c_void_p, C.c_void_p, C.c_longlong, C.c_int)
        def seek_cb(_archive, _data, offset, whence):
            try:
                return self.source.seek(offset, whence)
            except Exception as error:
                self.source.error = error
                return -1

        @C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_void_p)
        def close_cb(_archive, _data):
            return self.ARCHIVE_OK

        self.callbacks = (open_cb, read_cb, seek_cb, close_cb)
        result = self.lib.archive_read_set_seek_callback(self.archive, seek_cb)
        if result != self.ARCHIVE_OK:
            raise RuntimeError(f"archive_read_set_seek_callback failed: {self.error()}")
        result = self.lib.archive_read_open(self.archive, None, open_cb, read_cb, close_cb)
        if result != self.ARCHIVE_OK:
            raise RuntimeError(
                f"archive_read_open failed: {self.error()}; "
                f"remote source: {self.source.error or 'no range error recorded'}"
            )

    def _declare(self):
        P = C.c_void_p
        self.lib.archive_read_new.restype = P
        for name in ("archive_read_support_filter_all", "archive_read_support_format_7zip"):
            getattr(self.lib, name).argtypes = [P]
            getattr(self.lib, name).restype = C.c_int
        self.lib.archive_read_set_seek_callback.argtypes = [
            P,
            C.CFUNCTYPE(C.c_longlong, P, P, C.c_longlong, C.c_int),
        ]
        self.lib.archive_read_set_seek_callback.restype = C.c_int
        self.lib.archive_read_open.argtypes = [
            P,
            P,
            C.CFUNCTYPE(C.c_int, P, P),
            C.CFUNCTYPE(C.c_ssize_t, P, P, C.POINTER(P)),
            C.CFUNCTYPE(C.c_int, P, P),
        ]
        self.lib.archive_read_open.restype = C.c_int
        self.lib.archive_read_next_header.argtypes = [P, C.POINTER(P)]
        self.lib.archive_read_next_header.restype = C.c_int
        self.lib.archive_entry_pathname.argtypes = [P]
        self.lib.archive_entry_pathname.restype = C.c_char_p
        self.lib.archive_entry_size.argtypes = [P]
        self.lib.archive_entry_size.restype = C.c_longlong
        self.lib.archive_read_data.argtypes = [P, P, C.c_size_t]
        self.lib.archive_read_data.restype = C.c_ssize_t
        self.lib.archive_read_data_skip.argtypes = [P]
        self.lib.archive_read_data_skip.restype = C.c_int
        self.lib.archive_error_string.argtypes = [P]
        self.lib.archive_error_string.restype = C.c_char_p
        self.lib.archive_read_free.argtypes = [P]
        self.lib.archive_read_free.restype = C.c_int

    def error(self) -> str:
        message = self.lib.archive_error_string(self.archive)
        return message.decode(errors="replace") if message else "unknown libarchive error"

    def find_member(self, member: str):
        entry = C.c_void_p()
        while True:
            result = self.lib.archive_read_next_header(self.archive, C.byref(entry))
            if self.source.error:
                raise RuntimeError(f"remote range read failed: {self.source.error}")
            if result == self.ARCHIVE_EOF:
                raise RuntimeError(f"archive member not found: {member}")
            if result != self.ARCHIVE_OK:
                raise RuntimeError(f"archive header failed: {self.error()}")
            name = self.lib.archive_entry_pathname(entry).decode(errors="replace")
            size = self.lib.archive_entry_size(entry)
            if name == member:
                return entry, size
            self.lib.archive_read_data_skip(self.archive)

    def read(self, buffer, size: int) -> int:
        result = self.lib.archive_read_data(self.archive, buffer, size)
        if self.source.error:
            raise RuntimeError(f"remote range read failed: {self.source.error}")
        if result < 0:
            raise RuntimeError(f"7z member decompression failed: {self.error()}")
        return result

    def finish(self):
        self.lib.archive_read_free(self.archive)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--drive-id", required=True)
    parser.add_argument("--expected-archive-bytes", type=int, required=True)
    parser.add_argument("--member", required=True)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--lidar", default="/os_cloud_node/points")
    parser.add_argument("--imu", default="/stim300/imu/data_raw")
    parser.add_argument("--limit", type=int, default=110)
    parser.add_argument("--range-mib", type=int, default=8)
    parser.add_argument("--proxy", default="http://127.0.0.1:7897")
    parser.add_argument(
        "--probe-bytes",
        type=int,
        default=0,
        help="read this many decompressed member bytes and print a prefix, without creating a bag",
    )
    args = parser.parse_args()
    if args.expected_archive_bytes <= 0 or args.limit <= 0 or args.range_mib <= 0:
        parser.error("archive size, scan limit and range size must be positive")
    if args.probe_bytes < 0:
        parser.error("probe byte count must be nonnegative")
    if not args.probe_bytes:
        if args.out is None:
            parser.error("--out is required unless --probe-bytes is used")
        if args.out.exists() or args.out.with_name(args.out.name + ".partial").exists():
            parser.error("output path already exists; choose a new path")

    source = DriveRangeFile(
        args.drive_id,
        args.proxy,
        args.expected_archive_bytes,
        args.range_mib * 1024 * 1024,
    )
    print(
        f"public Drive file verified: {args.expected_archive_bytes:,} compressed bytes; "
        "using HTTP ranges, no full archive is stored",
        file=sys.stderr,
        flush=True,
    )
    archive = SevenZipReader(source)
    try:
        _entry, member_size = archive.find_member(args.member)
        print(f"archive member {args.member}: {member_size:,} bytes", file=sys.stderr, flush=True)
        if args.probe_bytes:
            buffer = C.create_string_buffer(min(args.probe_bytes, 8 * 1024 * 1024))
            data = bytearray()
            while len(data) < args.probe_bytes:
                n = archive.read(buffer, min(len(buffer), args.probe_bytes - len(data)))
                if not n:
                    break
                data.extend(buffer.raw[:n])
            print(f"probe decompressed {len(data)} bytes; prefix={bytes(data[:32]).hex()}")
            return 0

        output = args.out.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        ros_root = Path("/opt/ros/noetic/setup.bash")
        filter_script = Path(__file__).with_name("filter_raw_rosbag.py")
        if not ros_root.exists() or not filter_script.exists():
            raise RuntimeError("ROS Noetic or filter_raw_rosbag.py is missing")
        command = [
            sys.executable,
            str(filter_script),
            str(output),
            "--lidar",
            args.lidar,
            "--imu",
            args.imu,
            "--limit",
            str(args.limit),
            "--drain-after-limit",
        ]
        env = os.environ.copy()
        env["PYTHONPATH"] = "/opt/ros/noetic/lib/python3/dist-packages:" + env.get("PYTHONPATH", "")
        child = subprocess.Popen(command, stdin=subprocess.PIPE, env=env)
        try:
            buffer = C.create_string_buffer(8 * 1024 * 1024)
            decompressed = 0
            report_at = 1024 * 1024 * 1024
            while True:
                n = archive.read(buffer, len(buffer))
                if not n:
                    break
                child.stdin.write(buffer.raw[:n])
                decompressed += n
                while decompressed >= report_at:
                    print(
                        f"decompressed bag stream {decompressed:,}/{member_size:,} bytes",
                        file=sys.stderr,
                        flush=True,
                    )
                    report_at += 1024 * 1024 * 1024
            child.stdin.close()
            result = child.wait()
            if result:
                raise RuntimeError(f"ROS bag prefix filter failed with status {result}")
            if decompressed != member_size:
                raise RuntimeError(f"member size mismatch: expected {member_size}, got {decompressed}")
        except BaseException:
            if child.stdin and not child.stdin.closed:
                child.stdin.close()
            child.wait()
            raise
        print(f"finished {decompressed:,} decompressed bytes; archive member CRC was checked")
    finally:
        archive.finish()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2)
