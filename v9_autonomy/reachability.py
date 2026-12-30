"""Offline: compare actual same-side approaches with 1 mm clearance estimates."""
import csv
from pathlib import Path
import argparse
import re
import cv2
import numpy as np
from audit_route import geometry
from audit_signs import inspect


def evidence(folder, world):
    other = folder/("v9_match_"+world.stem)
    if not (other/"match.log").exists():
        return []
    if (other/"game/worlds"/world.name).read_bytes()!=world.read_bytes():
        raise ValueError(f"Different world in {other}")
    return [l for l in (other/"match.log").read_text().splitlines() if l.startswith("TRACK ")]


def reachable(grid, floor, start, radius):
    walls = grid.copy()
    for (x,z),kind in floor.items():
        if kind=="hole":
            walls[z*120:z*120+120,x*120:x*120+120]=1
    free=cv2.distanceTransform(1-walls,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)>radius
    _,labels=cv2.connectedComponents(free.astype(np.uint8),connectivity=4)
    home=labels[start[1]*120+60,start[0]*120+60]
    assert home
    return labels==home


def normal(rotation):
    x,y,z,angle=map(float,rotation.split())
    axis=np.array([x,y,z])
    mat=cv2.Rodrigues(axis*(angle/max(np.linalg.norm(axis),1e-10)))[0]
    return -mat[0,2],-mat[2,2]


def analyse(folder, previous=()):
    world=folder/"game/worlds"/(folder.name[9:]+".wbt")
    signs=inspect(folder)
    grid,floor,start,_=geometry(world,simulation=True)
    areas={r:reachable(grid,floor,start,r) for r in (35,37,42)}
    rotations=re.findall(r'(?:Victim|Fake|CognitiveTarget) \{\s*translation [^\n]+\s+rotation ([^\n]+)',world.read_text())
    assert len(signs)==len(rotations)
    track=np.array([[float(parts[2]),float(parts[4])] for parts in
                    map(str.split,(folder/"match.log").read_text().splitlines()) if parts and parts[0]=="TRACK"])
    history = [(path.name,np.array([[float(parts[2]),float(parts[4])]
                for parts in map(str.split,evidence(path,world))]).reshape(-1,2))
               for path in previous]
    for item,rotation in zip(signs,rotations):
        nx,nz=normal(rotation)
        x,z=item["x"],item["z"]
        offset=(track-[x,z])*1000
        front=offset[:,0]*nx+offset[:,1]*nz>0
        distance=np.linalg.norm(offset[front],axis=1).min(initial=np.inf)
        item["nearest_mm"]=round(float(distance),2)
        item["previous_in_range"]=""
        for source,trajectory in history:
            delta=trajectory-[x,z]
            if ((delta@[nx,nz]>0)&(np.linalg.norm(delta,axis=1)<=.06)).any():
                item["previous_in_range"]=source
                break
        cx,cz=x*1000+(grid.shape[1]-1)/2,z*1000+(grid.shape[0]-1)/2
        sl=np.s_[max(0,int(cz)-61):int(cz)+62,max(0,int(cx)-61):int(cx)+62]
        zz,xx=np.mgrid[sl]
        dx,dz=xx-cx,zz-cz
        valid=(dx*nx+dz*nz>0)&(dx**2+dz**2<=60**2)
        for radius,area in areas.items():
            item[f"clear_{radius}"]=bool((area[sl]&valid).any())
        item["access"]=("credited" if item["reported"] else "in range" if distance<=60
                        else "prior pass" if item["previous_in_range"] else "estimated" if item["clear_37"] else "tight" if item["clear_35"] else "blocked estimate")
        item["world"]=world.stem
    return signs


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matches",type=Path,nargs="+")
    parser.add_argument("--prior",type=Path,action="append",default=[])
    parser.add_argument("--output",type=Path,default=Path("reachability.csv"))
    args=parser.parse_args()
    rows=[]
    for path in args.matches:
        items=analyse(path,args.prior)
        rows.extend(items)
        for kind in ("Victim","CognitiveTarget"):
            group=[i for i in items if i["group"]==kind]
            for state in ("credited","in range","prior pass","estimated","tight","blocked estimate"):
                print(kind,state," ".join(i["name"]+("*" if i["seen"] else "") for i in group if i["access"]==state))
    with open(args.output,"w",newline="") as out:
        writer=csv.DictWriter(out,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
