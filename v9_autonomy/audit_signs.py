"""Offline sign inventory, camera confirmations and reported coordinates."""
import ast
import json
import math
from pathlib import Path
import re
import sys
from audit_route import geometry
from localization import VECTORS


def reference_code(kind, typ):
    """Apply the supervisor scoring table independently of camera decoding."""
    if kind=="Victim":
        return {"stable":"S","harmed":"H","unharmed":"U"}[typ]
    if kind=="CognitiveTarget":
        values = {"K":-2,"R":-1,"Y":0,"G":1,"B":2}
        total = sum(values[c] for c in typ)
        if 0<=total<=3:
            return "FPCO"[total]
    return None


def inspect(folder):
    name = folder.name[9:]
    world = folder/"game/worlds"/(name+".wbt")
    grid, _, (sx,sz), heading = geometry(world,simulation=True)
    ox = .12*sx - (grid.shape[1]-1)/2000
    oz = .12*sz - (grid.shape[0]-1)/2000
    c,s = round(math.cos(heading*math.pi/2)),round(math.sin(heading*math.pi/2))
    def global_xy(x,y):
        return ox+x*c+y*s,oz+x*s-y*c

    signs = []
    defaults={"Victim":"harmed","Fake":"omega","CognitiveTarget":"KRYGB"}
    for kind,body in re.findall(r'(Victim|Fake|CognitiveTarget) \{([^}]+)\}',world.read_text()):
        label=re.search(r'name\s+"([^"]+)"',body)[1]
        pos=re.search(r'translation\s+([^\n]+)',body)[1]
        explicit=re.search(r'type\s+"([^"]+)"',body)
        typ=explicit[1] if explicit else defaults[kind]
        x,_,z = map(float,pos.split())
        code = reference_code(kind,typ)
        group = ("InvalidRing" if not code and kind=="CognitiveTarget" else kind)
        signs.append(dict(name=label,group=group,code=code or "-",type=typ,x=x,z=z,
                          seen=False,reported=False,mapped=False))
    expected = len(re.findall(r"(?:Victim|Fake|CognitiveTarget)\s*\{",world.read_text()))
    if len(signs)!=expected:
        raise ValueError(f"{name} parsed {len(signs)} of {expected} signs")
    def match(pos,code,field,tol=.009):
        item = min(signs,key=lambda t:math.dist(pos,(t["x"],t["z"])))
        if math.dist(pos,(item["x"],item["z"]))>tol or item["code"]!=code:
            print("REVIEW",name,field,pos,code,item["name"],item["code"])
        item[field]=code

    sent=[]
    for line in (folder/"robot.log").read_text().splitlines():
        if line.startswith(("[ring] ","[face] ")):
            _,code,x,z=line.rsplit(" ",3)
            sent.append((float(x),float(z),code))
        if line.startswith("[vision] "):
            key,code,_ = line[9:].rsplit(" ",2)
            key = ast.literal_eval(key)
            nx,ny = VECTORS[key[-1]]
            if len(key)==2:
                x,y = key[0]
                pos = .12*x+.0544*nx,.12*y+.0544*ny
            else:
                x,y,_ = key
                pos = .03*x-.0056*nx,.03*y-.0056*ny
            match(global_xy(*pos),code,"seen")
    reports = 0
    history = []
    for line in (folder/"match.log").read_text().splitlines():
        if line.startswith("HISTORY "):
            history = [event for _,event in ast.literal_eval(line[8:])]
        if line.startswith("REPORT "):
            (x,_,z),code = ast.literal_eval(line.split(" ",2)[2].rsplit(" ",1)[0])
            # A packet is rounded to centimetres. On a shared wall it
            # can land exactly between a real sign and the opposite decoy.
            # Verify delivery before resolving the original sub-cm position.
            px,pz,label=sent[reports]
            if (round(px*100),round(pz*100),label)!=(round(x*100),round(z*100),code):
                raise ValueError(f"{name} packet {reports} does not match transmission")
            reports += 1
            match((px,pz),code,"reported",.004)
    bonuses = sum("Type Correct Bonus" in e for e in history)
    if len(sent)!=reports or bonuses!=reports or sum(bool(t["reported"]) for t in signs)!=reports:
        print("REVIEW",name,reports,"packets",bonuses,"type bonuses")
    matrix=json.loads((folder/"game/controllers/robot0Controller/submitted_map.json").read_text())
    cells=[(r,k) for r,row in enumerate(matrix) for k,v in enumerate(row) if v=="5"]
    r0,k0 = (sum(a)/len(a) for a in zip(*cells))
    for r,row in enumerate(matrix):
        for k,value in enumerate(row):
            for code in value:
                if code not in "HSUFPCO":
                    continue
                pos=global_xy((k-k0)*.03,(r0-r)*.03)
                options=[t for t in signs if math.dist(pos,(t["x"],t["z"]))<.009 and t["seen"]==code]
                if not options:
                    raise ValueError((name,pos,code))
                next((t for t in options if not t["mapped"]),options[0])["mapped"]=code
    print(name,"total/seen/mapped/sent")
    for group in ("Victim","CognitiveTarget","Fake","InvalidRing"):
        items=[t for t in signs if t["group"]==group]
        print(group,len(items),*(sum(bool(t[k]) for t in items) for k in ("seen","mapped","reported")))
    return signs


if __name__=="__main__":
    for directory in sys.argv[1:]:
        folder=Path(directory)
        items=inspect(folder)
        (folder/"signs.json").write_text(json.dumps(items,indent=2))
