"""Offline v9 route smoke test. Never included in the Erebus upload."""
import argparse
import contextlib
import math
from pathlib import Path
import sys
import time
import types
import struct
import cv2
import numpy as np
from audit_route import geometry
from config import IR_GAIN
from planner import BEAMS
from sensors import DistanceSensors
from test_upload import Device

WORLDS = Path(__file__).resolve().parent.parent/"Erebus-27.0.0/game/worlds"


class SilentWindow:
    def send(self, *args):
        pass


def make_battery():
    # Use the installed rules with simulated wheel speeds and floor contact.
    from importlib.util import module_from_spec, spec_from_file_location
    spec = spec_from_file_location("route_battery", WORLDS.parent/"controllers/MainSupervisor/battery.py")
    rules = module_from_spec(spec)
    spec.loader.exec_module(rules)
    battery = rules.Battery(0, SilentWindow())
    battery.reset(0, rules.sensor_types_from_proto(WORLDS.parent/"protos/custom_robot.proto"))
    return battery


class SimDevice(Device):
    def getValue(self):
        if self.name.startswith("wheel"):
            return self.bot.enc[self.name[:6]]
        return self.bot.ranges[self.name]

    def getImage(self):
        bot = self.bot
        pos = bot.tile(bot.x+.037*math.sin(bot.angle),bot.y+.037*math.cos(bot.angle))
        return {"hole":(20,20,20),"checkpoint":(224,225,225),
                "contact":(0,200,200),"swamp":(189,155,87)}.get(bot.floor.get(pos),(210,210,210))

    def imageGetGreen(self,image,w,x,y):
        return image[1]

    def imageGetBlue(self,image,w,x,y):
        return image[2]

    def send(self,payload):
        if payload==b"G":
            left = max(0,math.ceil(self.bot.limit-self.bot.time))
            self.bot.events.append(struct.pack("c f i i f",b"G",0.,left,left+60,self.bot.battery.level))
        if payload==b"E":
            self.bot.exited = True


class Drive:
    def __init__(self,world,limit):
        grid,self.floor,self.start,heading = geometry(world,simulation=True)
        self.x,self.y = .06+.12*self.start[0],-.06-.12*self.start[1]
        self.angle = heading*math.pi/2
        self.limit,self.time = limit,0.
        self.battery = make_battery()
        self.use_battery = True
        self.contacts = {key:object() for key,value in self.floor.items() if value=="contact"}
        self.enc = dict(wheel1=0.,wheel2=0.)
        self.speed = self.enc.copy()
        self.events = []
        self.visited = set()
        self.exited = False
        self.distance = cv2.distanceTransform(1-grid,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)
        self.names = list(DistanceSensors.DEVICE_NAMES.values())
        self.beams = [BEAMS[k] for k in DistanceSensors.DEVICE_NAMES]

    @staticmethod
    def tile(x,y):
        return math.floor(x/.12),math.floor(-y/.12)

    def getTime(self):
        return self.time

    def getDevice(self,name):
        return None if name.startswith("camera_") else SimDevice(self,name)

    def step(self,ms):
        dt = ms/1000
        self.time += dt
        if self.time>=self.limit:
            return -1
        left,right = self.speed["wheel2"]*.0205,self.speed["wheel1"]*.0205
        self.angle += (left-right)*dt/.052
        travel = (left+right)*dt/2
        x,y = self.x+travel*math.sin(self.angle),self.y+travel*math.cos(self.angle)
        if self.distance[round(-y*1000),round(x*1000)]>=37:
            self.x,self.y=x,y
            for key,speed in self.speed.items():
                self.enc[key]+=speed*dt
        tile = self.tile(self.x,self.y)
        if self.use_battery:
            self.battery.update(self.time,self.speed.values(),self.floor.get(tile)=="swamp")
            self.battery.contact(self.contacts.get(tile),not any(self.speed.values()),self.time)
            if self.battery.is_depleted:
                return -1
        if self.floor.get(tile)=="hole":
            return -1
        if max(abs(self.x-.06-tile[0]*.12),abs(-self.y-.06-tile[1]*.12))<.055:
            self.visited.add(tile)
        self.ranges={}
        # Sphere tracing through the 1 mm clearance field models seven
        # independent beams, including the curved-wall collision mesh.
        for name,(quarter,offset) in zip(self.names,self.beams):
            a=self.angle+quarter*math.pi/2
            s,c=math.sin(a),math.cos(a)
            x=(self.x+offset*c)*1000
            z=(-self.y+offset*s)*1000
            d=37.
            while d<325:
                i,j=round(z-d*c),round(x+d*s)
                if i<0 or j<0 or i>=self.distance.shape[0] or j>=self.distance.shape[1]:
                    break
                gap=float(self.distance[i,j])
                if gap<1:
                    break
                d+=gap
            self.ranges[name]=min(.8,(d-37)*.001*IR_GAIN)
        return 0


def run(name,seconds,folder,unlimited):
    start=time.perf_counter()
    world=WORLDS/(name+".wbt")
    drive=Drive(world,seconds)
    drive.use_battery = not unlimited
    # Isolate the Webots API replacement in this command-line process.
    api=types.ModuleType("controller")
    api.Robot=lambda:drive
    sys.modules["controller"]=api
    import robot
    robot.Robot=api.Robot
    from maze_controller import MazeController,Pinned
    bot=MazeController()
    bot._write_map=lambda:None
    bot._submit_map=lambda:None
    _,_,_,possible,checks,_=geometry(world)
    with (folder/(name+".log")).open("w") as log,contextlib.redirect_stdout(log):
        try:
            bot.run()
        except Pinned as exc:
            print("stuck",exc)
    elapsed=time.perf_counter()-start
    print(name,len(possible & drive.visited),"/",len(possible),"estimated tiles",
          len(checks & possible & drive.visited),"/",len(checks & possible),"accessible checks",
          "battery","unlimited" if unlimited else round(drive.battery.level,1),
          "home",drive.tile(drive.x,drive.y)==drive.start,"exit",drive.exited,
          round(drive.time,1),"simulated seconds in",round(elapsed,2),"s",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps",nargs="*",default=["world3"])
    parser.add_argument("--unlimited",action="store_true",help="Ignore battery for navigation testing")
    parser.add_argument("--seconds",type=float,default=480)
    parser.add_argument("--output",type=Path,default=Path("route_tests"))
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    for name in args.maps:
        if name not in {p.stem for p in WORLDS.glob("*.wbt")}:
            parser.error("Unknown world")
        run(name,args.seconds,args.output,args.unlimited)
