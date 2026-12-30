"""Exercise the actual upload file in a deterministic differential-drive maze."""
import math
import os
from pathlib import Path
import subprocess
import struct
import sys
import tempfile
import unittest


class Device:
    def __init__(self, bot, name):
        self.bot = bot
        self.name = name

    def enable(self, step):
        pass

    def setPosition(self, target):
        assert math.isinf(target)

    def setVelocity(self, speed):
        self.bot.speed[self.name[:6]] = speed

    def getValues(self):
        return [self.bot.x, 0, -self.bot.y]

    def getRollPitchYaw(self):
        return [0,0,-self.bot.angle]

    def getValue(self):
        if self.name.startswith("wheel"):
            return self.bot.enc[self.name[:6]]
        turn, offset = {
            "dsFL": (0,-.011), "dsFR": (0,.011), "dsB": (2,0),
            "dsLL": (-1,-.011), "dsLR": (-1,.011),
            "dsRL": (1,-.011), "dsRR": (1,.011)
        }[self.name]
        angle = self.bot.angle + turn*math.pi/2
        dx,dy = math.sin(angle), math.cos(angle)
        x,y = self.bot.x+offset*dy, self.bot.y-offset*dx
        result = .8
        for axis, edge, low, high in self.bot.walls:
            a,b,u,v = (x,y,dx,dy) if axis == "x" else (y,x,dy,dx)
            if abs(u) < 1e-8:
                continue
            t = (edge-a)/u
            if t > 0 and low <= b+t*v <= high:
                result = min(result, max(0, (t-.037)*2.78))
        return result

    def getImage(self):
        x = self.bot.x + .037*math.sin(self.bot.angle)
        y = self.bot.y + .037*math.cos(self.bot.angle)
        return bytes([30 if x > .06 and y < .06 else 180]*3)

    def getWidth(self):
        return 1

    getHeight = getWidth

    def imageGetRed(self, image, width, x, y):
        return image[0]

    imageGetGreen = imageGetBlue = imageGetRed

    def getQueueLength(self):
        return len(self.bot.events)

    def getBytes(self):
        return self.bot.events[0]

    def nextPacket(self):
        self.bot.events.pop(0)

    def send(self, payload):
        if os.environ.get("V9_FIELD_EXIT")=="1":
            if payload==b"G" and self.bot.y>.09:
                self.bot.events.append(struct.pack("c f i i f",b"G",0.,5,100,75.))
            elif payload==b"M":
                assert self.bot.y>.06
                self.bot.mapped = True
            elif payload==b"E":
                assert self.bot.mapped
                print("verified field exit")
            return
        if payload == b"M":
            assert math.hypot(self.bot.x, self.bot.y) < .012
            print("verified return")


class Robot:
    walls = [("x",x,-.06,.18) for x in (-.055,.175)] + [
        ("y",y,-.06,.18) for y in (-.055,.175)]

    def __init__(self):
        self.x = self.y = self.angle = self.time = 0.
        self.simulate_bind = bool(os.environ.get("V9_TEST_BIND"))
        self.relocate = bool(os.environ.get("V9_TEST_RELOCATE"))
        self.events = []
        self.speed = {"wheel1":0., "wheel2":0.}
        self.enc = self.speed.copy()

    def getDevice(self, name):
        if name in ("camera_left","camera_right"):
            return None
        assert name != "lidar"
        return Device(self, name)

    def getTime(self):
        return self.time

    def step(self, ms):
        dt = ms/1000
        self.time += dt
        assert self.time < 60
        for name, speed in self.speed.items():
            self.enc[name] += speed*dt
        l,r = self.speed["wheel2"]*.0205, self.speed["wheel1"]*.0205
        if self.simulate_bind and self.y > .10:
            if l*r < 0:
                return 0
            if l < 0 and r < 0:
                self.simulate_bind = False
                print("released turn")
        self.angle += (l-r)*dt/.052
        self.x += (l+r)*dt/2*math.sin(self.angle)
        self.y += (l+r)*dt/2*math.cos(self.angle)
        if self.relocate and .05 < self.x < .09 and self.y > .10 and l+r > 0 and math.sin(self.angle)<-.8:
            self.x = self.y = self.angle = 0.
            self.relocate = False
            self.events.append(b"L")
        assert -.021 < self.x < .141 and -.021 < self.y < .141
        assert not (self.x > .06 and self.y < .06)
        return 0


class UploadTest(unittest.TestCase):
    def test_return_and_submission(self):
        self.drive(False)

    def test_recover_stuck_turn(self):
        self.drive(True)

    def test_relocation(self):
        self.drive(False, True)

    def test_submit_before_field_exit(self):
        self.drive(False,field=True)

    def drive(self, bind, relocate=False,field=False):
        import json
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/"controller.py").write_bytes(Path(__file__).read_bytes())
            (root/"robot0Controller.py").write_bytes(
                Path(__file__).with_name("robot0Controller.py").read_bytes())
            run = subprocess.run([sys.executable, "robot0Controller.py"], cwd=root,
                                 capture_output=True, text=True, timeout=15,
                                 env=dict(os.environ, V9_FIELD_EXIT="1" if field else "0", V9_TEST_RELOCATE="1" if relocate else "", V9_TEST_BIND="1" if bind else ""))
            self.assertEqual(run.returncode, 0, run.stdout+run.stderr)
            if field:
                self.assertIn("verified field exit",run.stdout)
                self.assertTrue((root/"submitted_map.json").exists())
                return
            self.assertIn("verified return", run.stdout)
            if relocate:
                self.assertIn("[relocated] (0, 0)", run.stdout)
            if bind:
                self.assertIn("released turn", run.stdout)
            snapshot = json.loads((root/"live_map.json").read_text())
            self.assertEqual(sum(t["visited"] for t in snapshot["tiles"]), 3)
            matrix = json.loads((root/"submitted_map.json").read_text())
            self.assertEqual(matrix[7][7], "2")
            self.assertEqual(matrix[7][1], "5")
