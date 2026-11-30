"""Persistent UNIX-socket worker, with a single cached immutable map per replay."""
import argparse
from pathlib import Path
import socket
from time import perf_counter
from match import run, Map, write


def serve(path,cache,broad_fallback=False):
    start=perf_counter()
    bank=Map(cache)
    write(cache.with_suffix(".load.csv"),[dict(cache=cache.name,load_and_index_s=bank.load_s,startup_s=perf_counter()-start)])
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as listener:
        listener.bind(str(path))
        listener.listen(2)
        while True:
            conn,_=listener.accept()
            with conn,conn.makefile() as r:
                try:
                    a,b,arm=r.readline().rstrip("\n").split("\t")
                    run(Path(a),Path(b),bank,arm)
                    if broad_fallback and not (Path(a)/"winner.tsv").exists():
                        from fallback import broad
                        broad(Path(a),Path(b),bank,arm)
                    response=b"1"
                except Exception:
                    import traceback
                    traceback.print_exc()
                    response=b"0"
                try:
                    conn.sendall(response)
                except BrokenPipeError:
                    pass


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("socket",type=Path)
    p.add_argument("cache",type=Path)
    p.add_argument("--broad-fallback",action="store_true")
    a=p.parse_args()
    serve(a.socket,a.cache,a.broad_fallback)
