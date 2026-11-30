import argparse
from pathlib import Path
import socket
from surface import Bank,write
from guided import choose

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("socket",type=Path)
    p.add_argument("cache_dir",type=Path)
    p.add_argument("--scale",default="035")
    a=p.parse_args()
    tile=sorted(a.cache_dir.glob(f"*_{a.scale}.npz"))
    if not tile:
        raise RuntimeError("No R4 cached tiles")
    bank=Bank(tile)
    write(a.socket.with_suffix(".load.csv"),[dict(load_s=bank.load_s,tiles=len(tile),scale=a.scale)])
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as s:
        s.bind(str(a.socket));s.listen(3)
        while True:
            conn,_=s.accept()
            with conn,conn.makefile() as f:
                try:
                    folder,source,arm=f.readline().rstrip("\n").split("\t")
                    choose(Path(folder),Path(source),bank,arm)
                    response=b"1"
                except Exception:
                    import traceback
                    traceback.print_exc()
                    response=b"0"
                try:
                    conn.sendall(response)
                except BrokenPipeError:
                    pass
