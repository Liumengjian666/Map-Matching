#!/usr/bin/env python3
"""Display measured heights, observed-pixel weights and directional raster gradients."""
import argparse
from pathlib import Path
import struct

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def select(fn, center):
    header = struct.Struct("<Q16d2id")
    best = None
    with fn.open("rb") as f:
        while data := f.read(header.size):
            key, *values = header.unpack(data)
            rows, cols, mid = values[-3:]
            pose = np.array(values[:16]).reshape(4, 4, order="F")
            distance = np.linalg.norm(-pose[:3,:3].T@pose[:3,3]-center)
            arrays = 3*rows*cols
            if rows<5 or cols<5 or distance>15 or (best and mid<=best[0]):
                f.seek(arrays*4,1)
                continue
            grid=np.fromfile(f,dtype="<f4",count=arrays).reshape(3,rows*cols)
            if grid.size != arrays:
                raise ValueError("Incomplete raster")
            best=(mid,key,distance,pose,[v.reshape(rows,cols,order="F") for v in grid])
    if best is None:
        raise ValueError("No eligible frozen map voxel")
    return best


def gradient(height,mask,axis):
    out=np.full(height.shape,np.nan)
    for row,col in np.argwhere(mask):
        if 0<row<height.shape[0]-1 and 0<col<height.shape[1]-1 and all(
            (mask[row-1,col],mask[row+1,col],mask[row,col-1],mask[row,col+1])):
            room=np.array([height[row,col+1]-height[row,col-1],height[row+1,col]-height[row-1,col]])/.10
            out[row,col]=room@axis
    return out


def main():
    p=argparse.ArgumentParser()
    p.add_argument("map",type=Path)
    p.add_argument("results",type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    positions=pd.read_csv(args.results)
    center=positions[(positions.seconds==375)&(positions.arm=="SEED")][["x","y","z"]].to_numpy()[0]
    mid,key,distance,pose,(raw,smoothed,weights)=select(args.map,center)
    mask=weights>0
    axis=pose[:3,:3]@np.array([.975002,.22058,-.0267369])
    derivative=gradient(smoothed,mask,axis[:2])
    fig,ax=plt.subplots(1,3,figsize=(10.5,3.2),layout="constrained")
    fig.suptitle(f"Observed frozen voxel {key} · MID {1000*mid:.1f} mm · {distance:.1f} m from frame 375 s",fontsize=10)
    for plot,data,name in ((ax[0],np.where(mask,1000*raw,np.nan),"Weighted measured height (mm)"),
                            (ax[1],np.where(mask,1000*smoothed,np.nan),"Smoothed observed height (mm)"),
                            (ax[2],derivative,"Projected axial raster derivative")):
        image=plot.imshow(data,origin="lower",cmap="coolwarm")
        plot.set(title=name,xlabel="u (5 cm pixels)",ylabel="v (5 cm pixels)")
        fig.colorbar(image,ax=plot,shrink=.72)
    fig.savefig(args.out,dpi=135)

if __name__=="__main__":
    main()
