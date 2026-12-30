"""Offline-only checks using the supervisor trajectory and world geometry.

This file is excluded from the robot upload. Coordinates here are Webots tile
indices (x,z), independent of controller heading, map estimates and GPS jitter.
"""
from pathlib import Path
import ast
import math
import re
import sys

import cv2
import numpy as np


def area4_mesh(grid, world, text):
    """Project the bundled Area4_2 collision polygons and Wall boxes."""
    for match in re.finditer(r"Area4_2\s*\{([^}]+)\}",text):
        fields=dict(re.findall(r"(\w+) (\S+)",match[1]))
        direction=int(fields.get("DIR",0))
        origin=np.array([60+120*int(fields.get("X",0)),
                         60+120*int(fields.get("Y",0))-(5 if direction==0 else 0)])
        yaw=-direction*1.57
        rot=np.array([[math.cos(yaw),math.sin(yaw)],[-math.sin(yaw),math.cos(yaw)]])
        proto=(world.parent.parent/"protos/Area4_2.proto").read_text()
        # The nested group is translated from the centre of its first tile.
        shift=np.fromstring(re.search(r"Solid \{\s+translation ([^\n]+)\s+children",proto)[1],sep=" ")
        for entry in re.finditer(r"(Solid|Wall) \{\s+translation ([-.0-9e+ ]+)\n\s*(?:rotation ([^\n]+))?\s*(.*?)(?=name \"wall)",proto,re.S):
            kind,pos,axis,body=entry.groups()
            move=np.fromstring(pos,sep=" ")+shift
            rotation=np.eye(3)
            if axis:
                vec=np.fromstring(axis,sep=" ")
                rotation=cv2.Rodrigues(vec[:3]*vec[3]/np.linalg.norm(vec[:3]))[0]
            if kind=="Wall":
                w,_,d=np.fromstring(re.search(r"size ([^\n]+)",body)[1],sep=" ")/2
                points=np.array([[-w,0,-d],[w,0,-d],[w,0,d],[-w,0,d]])
                faces=[range(4)]
            else:
                coords=re.search(r"point\s*\[([^\]]+)\]",body)[1]
                points=np.fromstring(coords.replace(","," "),sep=" ").reshape(-1,3)
                indices=re.search(r"coordIndex\s*\[([^\]]+)\]",body)[1]
                faces=[list(map(int,re.findall(r"\d+",v))) for v in indices.split("-1")]
            xz=(points@rotation.T+move)[:,[0,2]]
            pixels=np.rint(origin+1000*xz@rot.T).astype(np.int32)
            for face in faces:
                if len(face)>=3:
                    cv2.fillPoly(grid,[pixels[face]],1)


def geometry(world, radius=37, simulation=False, curved_tiles=None):
    text = world.read_text()
    width, height = (int(re.search(key+r" (\d+)", text)[1]) for key in ("width","height"))
    grid = np.zeros((height*120+1,width*120+1),np.uint8)
    grid[[0,-1],:] = 1
    grid[:,[0,-1]] = 1
    holes, checkpoints = set(), set()
    floor = {}

    def walls(x, z, size, sides):
        corners = [(x,z),(x+size,z),(x+size,z+size),(x,z+size),(x,z)]
        for a,b,w in zip(corners,corners[1:],sides):
            if w:
                cv2.line(grid,a,b,1,10)

    for tile in re.findall(r"DEF \w+ (?:worldTile|halfTile) {(.*?)}", text,re.S):
        # Webots saves sparse worlds without fields equal to PROTO defaults.
        fields = dict(xPos="0",zPos="0",floor="FALSE",trap="FALSE",
                      checkpoint="FALSE",start="FALSE",topWall="0",
                      rightWall="0",bottomWall="0",leftWall="0")
        fields.update(re.findall(r"(\w+) (\w+)",tile))
        x,z = key = int(fields["xPos"]),int(fields["zPos"])
        if fields["start"]=="TRUE":
            start = key
            heading = next((i for i,k in enumerate(("top","right","bottom","left"))
                            if fields[k+"Wall"]=="0"),0)
        floor[key] = next((k for k in ("checkpoint","contact","swamp")
                           if fields.get(k)=="TRUE"),"floor")
        if fields["checkpoint"]=="TRUE":
            checkpoints.add(key)
        if fields["floor"]=="FALSE" or fields["trap"]=="TRUE":
            holes.add(key)
            floor[key] = "hole"
        walls(x*120,z*120,120,[int(fields[k+"Wall"]) for k in ("top","right","bottom","left")])
        for number, side in re.findall(r"tile([1-4])Walls\s*\[([^\]]+)\]",tile):
            i = int(number)-1
            walls(x*120+i%2*60,z*120+i//2*60,60,map(int,re.findall(r"\d+",side)))
        # curvedWall.proto uses a 55-65 mm annular quarter around
        # one corner of each 60 mm quadrant, with Webots Y-up rotation.
        curves = re.search(r"curve\s*\[([^\]]+)\]",tile)
        if curves:
            for i,rot in enumerate(map(int,re.findall(r"\d+",curves[1]))):
                if not rot:
                    continue
                if curved_tiles is not None:
                    curved_tiles.add(key)
                dx,dz = [(0,60),(0,0),(60,0),(60,60)][rot-1]
                start_angle = [-90,0,90,180][rot-1]
                origin = x*120+i%2*60+dx,z*120+i//2*60+dz
                cv2.ellipse(grid,origin,(60,60),0,start_angle,start_angle+90,1,10)
    for p,r,b in re.findall(r"DEF OBSTACLE\d+ Solid {\s*translation ([^\n]+)\s+rotation ([^\n]+).*?size ([^\n]+)",text,re.S):
        x,_,z = map(float,p.split())
        w,_,h = map(float,b.split())
        box = cv2.boxPoints(((x*1000+60*(width+1), z*1000+60*(height+1)),
                             (w*1000,h*1000),-math.degrees(float(r.split()[-1]))))
        cv2.fillConvexPoly(grid,np.rint(box).astype(np.int32),1)
    area4_mesh(grid,world,text)
    if simulation:
        return grid,floor,start,heading
    for x,z in holes:
        grid[z*120:z*120+120,x*120:x*120+120]=1
    distance = cv2.distanceTransform(1-grid, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    _,labels = cv2.connectedComponents((distance>radius).astype(np.uint8),connectivity=4)
    home = labels[start[1]*120+60,start[0]*120+60]
    assert home
    possible = set()
    for x in range(width):
        for z in range(height):
            if np.any(labels[z*120+5:z*120+115,x*120+5:x*120+115]==home):
                possible.add((x,z))
    return width,height,start,possible,checkpoints,holes


def measure(folder, world):
    curves = set()
    w,h,start,possible,checks,holes = geometry(world,curved_tiles=curves)
    visited = set()
    lines = (folder/"match.log").read_text().splitlines()
    events = []
    t = n = None
    for line in lines:
        if line.startswith("HISTORY "):
            events = [entry[1] for entry in ast.literal_eval(line[8:])]
        if not line.startswith("TRACK "):
            continue
        _,t,x,y,z,battery,n,at_home,sent = line.split()
        x,z = float(x)/.12+w/2,float(z)/.12+h/2
        if max(abs(x-round(x)),abs(z-round(z))) < .46:
            visited.add((round(x),round(z)))
    if t is None:
        raise RuntimeError(f"No trajectory in {folder}. Check match.log and webots.log")
    return dict(tiles=len(visited & possible), reachable=len(possible),
                missed=sorted(possible-visited), extra=sorted(visited-possible),
                checks=int(n)-1, checkpoints=len(checks & possible),
                curves=len(curves & possible & visited), curved=len(curves & possible),
                seconds=float(t), home=at_home=="True", battery=float(battery), sent=sent=="True",
                exited="Successful Exit" in events,
                rings=sum("Successful Target Type Correct" in e for e in events),
                faces=sum("Successful Victim Type Correct" in e for e in events),
                errors=sum("misidentif" in e.lower() for e in events),
                relocations=(folder/"robot.log").read_text().count("[relocated]"),
                accuracy=next((e.split()[-1] for e in events if e.startswith("Map Correctness")), ""),
                score=next((float(line.split()[1]) for line in reversed(lines)
                            if line.startswith("SCORE ")), None))


def audit(folder, world):
    result = measure(folder, world)
    print(world.stem, ("{tiles} / {reachable} missed {missed} extra {extra} "
          "checks {checks} / {checkpoints} accessible curved tiles {curves} / {curved} "
          "time {seconds} home {home} battery {battery} map {sent} exit {exited} "
          "correct targets {rings} correct faces {faces} errors {errors} relocations {relocations} "
          "Map Correctness {accuracy} score {score}").format(**result), flush=True)
if __name__ == "__main__":
    for directory in sys.argv[1:]:
        folder = Path(directory)
        world = folder/"game/worlds"/(folder.name.split("_",2)[-1]+".wbt")
        audit(folder, world)
