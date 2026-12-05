"""Replay the same frozen hard input from volatile PCDs, including actual recovery."""
import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import shutil
import subprocess

from evaluate import rows


def compare(left,right,keys):
    a,b=rows(left),rows(right)
    return bool(a) and len(a)==len(b) and all(x[key]==y[key] for x,y in zip(a,b) for key in keys)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("runner",type=Path)
    p.add_argument("disk_input",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("target",type=Path)
    p.add_argument("tile",type=Path)
    p.add_argument("disk_result",type=Path)
    args=p.parse_args()
    inp=args.output/"input"
    inp.mkdir(parents=True)
    for name in ("anchor.tsv","imu.tsv"):
        shutil.copyfile(args.disk_input/name,inp/name)
    with ExitStack() as stack, (inp/"scans.tsv").open("w") as scans:
        for line in (args.disk_input/"scans.tsv").read_text().splitlines():
            stamp,name=line.split()
            handle=os.memfd_create(name,os.MFD_CLOEXEC)
            stack.callback(os.close,handle)
            with os.fdopen(os.dup(handle),"wb") as file:
                file.write((args.disk_input/name).read_bytes())
            print(stamp,f"/proc/{os.getpid()}/fd/{handle}",file=scans)
        scans.flush()
        replay=args.output/"memfd"
        invoke=[str(Path(__file__).with_name("run_case.sh")),str(args.runner),str(inp),str(replay),
                str(args.target),str(args.tile),"T10","X","1.9"]
        subprocess.run(invoke,env={**os.environ,"T11_WARMUP":"12"},check=True)
        state=["stamp_ns","updates"]+[f"state{i}{j}" for i in range(4) for j in range(4)]
        policy=["stamp_ns","risk_state","reason","path","admitted","switch"]
        assert compare(args.disk_result/"trajectory.csv",replay/"trajectory.csv",state)
        assert compare(args.disk_result/"t11_policy.csv",replay/"t11_policy.csv",policy)
        candidates=["frame","kind","index","u_m","native_cost","pose"]
        assert compare(args.disk_result/"t5_bank.csv",replay/"t5_bank.csv",candidates)
        assert any(q["switch"]=="1" for q in rows(replay/"t11_policy.csv"))
        print("24 poses, decisions and search banks identical; full recovery emitted a switch.")


if __name__=="__main__":main()
