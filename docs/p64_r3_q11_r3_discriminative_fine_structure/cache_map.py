import argparse
from pathlib import Path

import numpy as np
from model import cache

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("input",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("xyz",type=float,nargs=3)
    p.add_argument("--radius",type=float,default=9.)
    p.add_argument("--leaf",type=float,default=.07)
    a=p.parse_args()
    cache(a.input,a.output,np.array(a.xyz),a.radius,a.leaf)
