"""Autonomous v9 controller. All decisions use onboard measurements."""
import json
import math
import statistics
import struct
from pathlib import Path

from config import TILE_SIZE_M, TURN_SPEED, WALL_DISTANCE_M
from floor_detection import FloorSensor, classify_floor
from localization import TilePose, DIRECTIONS, VECTORS
from rings import RingReader
from mapping import MazeMap
from navigation import FrontierNavigator, MatchClock
from planner import diagonal_escape, bypass, integrate, clear, route
from robot import RobotHardware, angle_difference
from sensors import DistanceSensors


def centre(tile):
    return tuple(i*TILE_SIZE_M for i in tile)


class EndMatch(Exception):
    pass


class Relocated(Exception):
    """Cancel the entire current manoeuvre when the supervisor moves us."""


class Pinned(Exception):
    """No verified way to move. Wait for the supervisor to relocate us."""


class MazeController:
    def __init__(self):
        self.hardware = RobotHardware()
        self.hardware.configure_motor_sides("v9")
        self.sensors = DistanceSensors(self.hardware.robot)
        self.floor = FloorSensor(self.hardware.robot)
        self.maze = MazeMap()
        self.navigator = FrontierNavigator(self.maze)
        self.map_path = Path.cwd() / "live_map.json"
        self.position = (0., 0.)
        self.points = {}
        self.tracks = {}
        self.emitter = self.hardware.robot.getDevice("emitter")
        self.receiver = self.hardware.robot.getDevice("receiver")
        self.receiver.enable(32)
        self.next_info = 0.
        self.energy = 100.
        self.seconds = 480
        self.clock = MatchClock()
        self.charging = None
        self.unusable = set()
        self.finishing = False
        self.recheck = set()
        self.partial = set()
        self.retried = set()
        self.reader = RingReader(self.hardware.robot)
        self.reported = set()
        self.attempted = set()
        self.probed = set()
        self.collecting = False
        self.detours = 0
        self.previous_tile = None
        self.irregular_walls = False
        self.reverse_arrival = None
        self.last_upload = -1.
        self.reopened = set()

    def tick(self):
        hw = self.hardware
        if hw.step() == -1:
            raise EOFError
        if hw.time() >= self.next_info:
            self.emitter.send(b"G")
            self.next_info = hw.time()+.5
        while self.receiver.getQueueLength():
            packet = self.receiver.getBytes()
            self.receiver.nextPacket()
            if packet == b"L":
                raise Relocated
            if packet[:1] == b"G" and len(packet) == struct.calcsize("c f i i f"):
                _, _, sim, real, self.energy = struct.unpack("c f i i f", packet)
                self.seconds = self.clock.remaining(hw.time(),sim,real)
        # Retain a smaller emergency reserve only on an unobstructed
        # last straight with ample time to upload and request exit.
        guard = 1.65 if getattr(self,"final_straight",False) and self.seconds>60 else 2.
        if self.seconds <= 5 or self.energy <= guard:
            raise EndMatch
        gps, yaw, wheels = hw.position(), hw.yaw(), hw.wheel_positions()
        if (gps is None or yaw is None or wheels is None or
                not all(map(math.isfinite, (*gps, yaw, *wheels)))):
            raise RuntimeError("invalid localization")
        self.angle = angle_difference(self.pose.start_yaw, yaw)
        measured = self.pose.tile_local_offset(gps, (0, 0))
        if math.dist(measured, self.position) > .035:
            raise Pinned("GPS discontinuity")
        # Encoder prediction removes GPS jitter without lag when in motion.
        travel = .0205 * (sum(wheels)-sum(self.wheels))/2
        self.wheels = wheels
        self.position = tuple(.88*(x+travel*d)+.12*m for x,d,m in zip(
            self.position, (math.sin(self.angle), math.cos(self.angle)), measured))
        self.raw = self.sensors.read()
        self.rgb = self.floor.read_rgb()
        if self.rgb is None or None in self.raw.values():
            raise RuntimeError("missing floor or range sample")
        self.reader.scan(self.position, self.angle, self.maze, self.raw)
        self.maze.trace_walls(self.position,self.angle,self.raw)
        integrate(self.points, self.position, self.angle, self.raw)

    def turn(self, target):
        hw = self.hardware
        for attempt in range(3):
            deadline = hw.time()+3.5
            while hw.time() < deadline:
                error = angle_difference(target, self.angle)
                if abs(error) < .018:
                    hw.stop()
                    self.tick()
                    return
                if self.reader.hold:
                    hw.stop()
                    for _ in range(3):
                        self.tick()
                    continue
                speed = math.copysign(min(TURN_SPEED, max(.28, abs(error)*6)), error)
                hw.set_wheels(speed, -speed)
                self.tick()
            hw.stop()
            if attempt == 2:
                break
            # A wheel can bind against the end of a partition. Shift up to
            # 6 mm toward the clearer end and retry the absolute heading.
            front = min(self.raw["front_left"], self.raw["front_right"])
            reverse = self.raw["back"] > front or self.floor.is_hole(self.rgb)
            for _ in range(7):
                if reverse:
                    if self.raw["back"] < .035:
                        break
                    hw.set_wheels(-1.3,-1.3)
                else:
                    if (self.floor.is_hole(self.rgb) or
                            min(self.raw["front_left"],self.raw["front_right"]) < .035):
                        break
                    hw.set_wheels(1.3,1.3)
                self.tick()
            hw.stop()
        raise Pinned("turn stalled")

    def nearby_reports(self, tile):
        """Use a settled stop for quarter-wall signs, then restore the pose."""
        if (self.finishing or self.charging or self.maze.terrain.get(tile)=="contact" or
                math.dist(self.position,centre(tile))>.016 or self.floor.is_hole(self.rgb)):
            return
        # A turn towards a partition often reveals a second sign on
        # the same wall. Recheck new confirmations before leaving.
        for _ in range(3):
            if not self.probe_sign():
                break

    def probe_sign(self):
        for key,(sign,code) in list(self.reader.signs.items()):
            if (self.seconds<45 or self.energy<22 or key in self.reported
                    or key in self.probed):
                continue
            dx,dy = (a-b for a,b in zip(sign,self.position))
            nx,ny = VECTORS[key[-1]]
            if dx*nx+dy*ny < .041 or math.hypot(dx,dy)>.074:
                continue
            self.probed.add(key)
            if math.hypot(dx,dy)<=.057:
                self.transmit(key,sign,code)
                return True
            hw = self.hardware
            start,heading = self.position,self.angle
            self.turn(math.atan2(dx,dy))
            for _ in range(31):
                if (math.dist(self.position,sign)<.056 or math.dist(self.position,start)>.018
                        or min(self.raw["front_left"],self.raw["front_right"])<.015
                        or self.floor.is_hole(self.rgb)):
                    break
                hw.set_wheels(1.,1.)
                self.tick()
            hw.stop()
            if math.dist(self.position,sign)<.058:
                self.transmit(key,sign,code)
            for _ in range(32):
                if math.dist(self.position,start)<.001 or self.raw["back"]<.015:
                    break
                hw.set_wheels(-1.,-1.)
                self.tick()
            hw.stop()
            self.turn(heading)
            return True
        return False

    def report(self, tile):
        candidates = dict(self.reader.signs) if self.collecting else {}
        for direction in DIRECTIONS:
            key = tile,direction
            codes = self.maze.wall_tokens.get(key)
            if codes:
                sign = tuple(a+.0544*b for a,b in zip(centre(tile),VECTORS[direction]))
                candidates[key] = sign,next(iter(codes))
        for key,(sign,code) in candidates.items():
            direction = key[-1]
            if key in self.reported or self.energy<8 or self.seconds<12:
                continue
            if sum((a-b)*v for a,b,v in zip(sign,self.position,VECTORS[direction]))<.035:
                continue
            distance = math.dist(self.position,sign)
            if distance > .067 or math.dist(self.position, centre(tile)) > .016:
                continue
            hw = self.hardware
            if distance > .057 and self.seconds > 20 and self.energy > 12:
                if key in self.attempted:
                    continue
                self.attempted.add(key)
                # The grid drive stops within 6 mm of centre. This is
                # occasionally just outside the 60 mm reporting radius.
                heading = self.angle
                normal = DIRECTIONS.index(direction)*math.pi/2
                reverse = abs(angle_difference(normal,heading)) > 2.98
                if not reverse:
                    self.turn(normal)
                start = self.position
                for _ in range(17):
                    gap = self.raw["back"] if reverse else min(
                        self.raw["front_left"],self.raw["front_right"])
                    if (gap < .014 or self.floor.is_hole(self.rgb) or
                            math.dist(self.position,sign) < .055 or
                            math.dist(self.position,start) > .010):
                        break
                    speed = -.95 if reverse else .95
                    hw.set_wheels(speed,speed)
                    self.tick()
                hw.stop()
                if not reverse:
                    self.turn(heading)
            if math.dist(self.position,sign)>.059:
                continue
            self.transmit(key,sign,code)

    def transmit(self,key,sign,code):
        hw = self.hardware
        hw.stop()
        # The supervisor checks linear AND angular velocity. Allow the
        # wheels to settle after a camera sweep or a short adjustment.
        for _ in range(48 if len(key)==3 else 44 if code in "HSU" else 40):
            self.tick()
        if math.dist(self.position, sign) > .059:
            return
        x,z = self.pose.expected_center(tuple(a/TILE_SIZE_M for a in sign))
        self.emitter.send(struct.pack("i i c",round(x*100),round(z*100),code.encode()))
        self.reported.add(key)
        print("[face]" if code in "HSU" else "[ring]", key, code, x, z, flush=True)
        for _ in range(3 if code in "HSU" else 1):
            self.tick()

    def observe(self):
        samples = []
        for _ in range(4):
            self.tick()
            samples.append(self.raw)
        d = {k: statistics.median(s[k] for s in samples) for k in self.raw}
        tile = self.pose.tile
        offset = math.dist(self.position, centre(tile))
        # Centimetre-scale drift can put a valid head-on view just beyond
        # the wall drawing tolerance. Reopen only on two long clear rays.
        if (.012 <= offset < .025
                and min(d["front_left"],d["front_right"])>(.19 if offset<.017 else .30)
                and self.maze.reconsider_wall(tile,self.pose.heading,
                                              (d["front_left"],d["front_right"]))):
            neighbor = self.maze.neighbor(tile,self.pose.heading)
            self.reopened.add((tile,neighbor))
            self.partial.add(frozenset((tile,neighbor)))
            print("[offset reopening]",tile,neighbor)
        if offset < .012:
            self.maze.record_sensor_geometry(tile, self.pose.heading, d,
                                             self.hardware.position(), self.pose)
            for view, pair in (("front", ("front_left", "front_right")),
                               ("left", ("left_front", "left_rear")),
                               ("right", ("right_front", "right_rear"))):
                a, b = (d[k] for k in pair)
                direction = self.pose.relative_direction(view)
                neighbor = self.maze.neighbor(tile, direction)
                if view == "front" and self.maze.reconsider_wall(tile,direction,(a,b)):
                    self.reopened.add((tile,neighbor))
                    self.partial.add(frozenset((tile,neighbor)))
                    print("[reopened]", tile, neighbor)
                # Close loops between observed tiles without taking a long
                # detour to repeat the first route. Recheck before driving.
                if (min(a,b) > .129 and neighbor in self.maze.visited and
                        (tile,neighbor) not in self.navigator.blocked):
                    self.maze.set_edge(tile, direction, "open")
                if max(a,b) < WALL_DISTANCE_M:
                    if self.maze.edge(tile, direction) == "open":
                        continue
                    self.maze.set_edge(tile, direction, "wall")
                    for i in range(5):
                        self.maze.record_wall_segment(tile, direction, i)
        if tile != (0,0) and self.maze.terrain.get(tile) in (None, "unknown", "floor"):
            terrain = classify_floor(self.rgb)
            if terrain != "hole" and math.dist(self.position, centre(tile)) < .018:
                self.maze.set_terrain(tile, terrain)
        self.report(tile)
        print("sample", tile,self.pose.heading, self.rgb, round(d["front_left"],3),round(d["front_right"],3),round(self.energy,1))
        if self.hardware.time()-self.last_upload > .5:
            self._write_map()
            self.last_upload = self.hardware.time()

    def retreat(self, trail, scan_edge=False):
        """Reverse the measured trajectory, including detour turns."""
        hw = self.hardware
        deadline = hw.time()+14
        anchor, moved = self.position, hw.time()
        for target in reversed(trail):
            while math.dist(self.position, target) > .010:
                dx, dy = (b-a for a,b in zip(self.position, target))
                heading = math.atan2(-dx, -dy)
                error = angle_difference(heading, self.angle)
                if hw.time() > deadline:
                    raise Pinned(f"retreat timed out at {self.position}, target {target}")
                if math.dist(anchor, self.position) > .005:
                    anchor, moved = self.position, hw.time()
                elif hw.time()-moved > 1.8:
                    # Backing straight into a projecting corner can pin one
                    # wheel. Angle the rear away from the nearer side first.
                    side = 1 if self.raw["left_rear"] < self.raw["right_rear"] else -1
                    hw.stop()
                    self.turn(heading - side*.55)
                    for _ in range(8):
                        if self.raw["back"] < .014:
                            break
                        hw.set_wheels(-1.5,-1.5)
                        self.tick()
                    hw.stop()
                    anchor, moved = self.position, hw.time()
                    continue
                if abs(error) > .35:
                    hw.stop()
                    self.turn(heading)
                    continue
                if self.raw["back"] < .014:
                    hw.stop()
                    self.tick()
                    if self.raw["back"] < .014:
                        raise Pinned(f"rear contact at {self.position}, target {target}")
                    continue
                # During a failed straight probe the return track can
                # pass within reporting range of a quarter-wall ring.
                if (scan_edge and self.energy>25 and self.seconds>50
                        and "contact" in self.maze.terrain.values()
                        and not self.floor.is_hole(self.rgb)):
                    for key,(sign,code) in list(self.reader.signs.items()):
                        if (len(key)==3 and code in "FPCO" and key not in self.reported
                                and math.dist(self.position,sign)<.056
                                and sum((a-b)*v for a,b,v in zip(
                                    sign,self.position,VECTORS[key[-1]]))>.035):
                            before = hw.time()
                            self.transmit(key,sign,code)
                            deadline += hw.time()-before
                            moved = hw.time()
                            scan_edge = False
                            break
                correction = 4*error
                hw.set_wheels(-1.7+correction, -1.7-correction)
                self.tick()
            hw.stop()
        self.tick()

    def settle_after_stall(self, goal):
        """At a corner past the boundary, try leaving tangential contact
        toward the new centre before reversing into the same corner."""
        hw = self.hardware
        hw.stop()
        for _ in range(5):
            self.tick()
        dx, dy = (b-a for a,b in zip(self.position, goal))
        if max(abs(dx), abs(dy)) > .046 or self.floor.is_hole(self.rgb):
            return False
        self.turn(math.atan2(dx,dy))
        for _ in range(45):
            if self.floor.is_hole(self.rgb):
                hw.stop()
                return False
            if (math.dist(self.position, goal) < .009 or
                    min(self.raw["front_left"],self.raw["front_right"]) < .030):
                break
            hw.set_wheels(1.3,1.3)
            self.tick()
        hw.stop()
        self.tick()
        return math.dist(self.position, goal) < .043 and not self.floor.is_hole(self.rgb)

    def probe_edge(self, dest, trail):
        """A box may leave room for entry but no space to turn around.

        Probe only the last few millimetres of an already straight approach.
        Require a settled centre inside the boundary, then back out. Do not
        add a through route to a tile we could only enter at the edge.
        """
        hw = self.hardware
        target = centre(dest)
        hw.stop()
        start = self.position
        for _ in range(45):
            remaining = math.dist(self.position, target)
            if (remaining <= .052 or math.dist(self.position,start) > .019
                    or self.floor.is_hole(self.rgb)
                    or min(self.raw["front_left"],self.raw["front_right"]) <= .009):
                break
            hw.set_wheels(.65,.65)
            self.tick()
        hw.stop()
        positions = []
        for _ in range(10):
            self.tick()
            positions.append(self.pose.tile_local_offset(hw.position(), (0,0)))
        settled = tuple(map(statistics.mean,zip(*positions)))
        if (max(abs(a-b) for a,b in zip(target,settled)) < .055
                and not self.floor.is_hole(self.rgb)):
            self.maze.visited.add(dest)
            self.maze.set_terrain(dest, classify_floor(self.rgb))
            print("[edge entry]", dest, settled)
        if math.dist(trail[-1],self.position) > .012:
            trail.append(self.position)

    def cross(self, dest):
        hw = self.hardware
        origin = centre(self.pose.tile)
        goal = centre(dest)
        trail = [self.position]
        edge = frozenset((self.pose.tile, dest))
        known = self.tracks.get(edge, ())
        # An offset landing behind the centre line can put the side
        # beams against the preceding partition. Advance on the two
        # clear forward rays and re-sample before selecting a bypass.
        fresh_offset = ((self.pose.tile,dest) in self.reopened and not known
                        and edge not in self.retried and math.dist(self.position,origin)>=.012)
        if fresh_offset:
            dx,dy = VECTORS[self.pose.heading]
            for _ in range(32):
                along = (self.position[0]-origin[0])*dx+(self.position[1]-origin[1])*dy
                if (along>=.005 or self.floor.is_hole(self.rgb)
                        or min(self.raw["front_left"],self.raw["front_right"])<.075):
                    break
                hw.set_wheels(1.25,1.25)
                self.tick()
            hw.stop()
            for _ in range(4):
                self.tick()
            trail.append(self.position)
            print("[offset scan]",self.position,self.raw)
        # Repeated rotation while seeking a gap can consume more energy
        # than crossing several tiles. Cap unproductive probes without
        # shortening the time allowed for replaying a verified route.
        freeform = self.irregular_walls and self.pose.tile in self.maze.freeform
        economy = not known and (freeform or (len(self.maze.visited)>=20
                   and "contact" not in self.maze.terrain.values()))
        closest = math.dist(self.position,goal)
        last_gain = hw.time()
        initial_energy = self.energy
        deadline = hw.time()+10
        waypoint = None
        progress = self.position
        since = hw.time()
        reason = "timeout"
        rescanned = False
        # A sign on the far wall can reflect like a much nearer surface.
        # Probe a centred lane incrementally, checking each fresh pair.
        # Sparse IR hits often cover just one side of a partition. Extend
        # that side to the seam so the wheel clears the end of the wall.
        cap = []
        fl, fr = self.raw["front_left"], self.raw["front_right"]
        if min(fl,fr) < .092 and max(fl,fr) > .13 and math.dist(self.position, origin) < .015:
            dx, dy = goal[0]-origin[0], goal[1]-origin[1]
            side = -1 if fl < fr else 1
            cap = [(origin[0]+dx/2+side*t*dy,origin[1]+dy/2-side*t*dx)
                   for t in (0.,.20,.40)]
        if cap:
            self.partial.add(edge)
        direct = (math.dist(self.position, origin) < .022 and
                  min(self.raw["front_left"], self.raw["front_right"]) > .098)
        lane = bypass(origin,goal,self.raw) if cap and not known and edge in self.retried else []
        # From an offset landing, follow the gap parallel to the adjacent
        # edge before recentering. A diagonal here cuts across the wall tip.
        if not known and math.dist(self.position,origin) > .032:
            ux,uy = ((b-a)/TILE_SIZE_M for a,b in zip(origin,goal))
            ox,oy = (a-b for a,b in zip(self.position,origin))
            offset = ox*uy-oy*ux
            if (abs(offset) > .031 and ox*ux+oy*uy > .008
                    and min(fl,fr) > .065):
                gap = math.copysign(.054,offset)
                lane = [(goal[0]-.009*ux+gap*uy, goal[1]-.009*uy-gap*ux),goal]
        offset_probe = False
        if known:
            landing = min((known[0],known[-1]),key=lambda pt: math.dist(pt,goal))
            if min(abs(a-b) for a,b in zip(landing,goal)) > .030:
                # Replay the verified path to an offset junction before
                # attempting any motion toward its obstructed centre.
                return self.replay(known, goal)
        if ((self.pose.tile,dest) in self.reopened
                and (edge in self.retried or fresh_offset)
                and not known and not cap and min(fl,fr) > .16):
            # Approach parallel to a clear side of an internal partition.
            # Stay off the centre line until the far surface is visible.
            dx,dy = VECTORS[self.pose.heading]
            for side,name in ((1,"right"),(-1,"left")):
                adjacent = self.pose.tile[0]+side*dy, self.pose.tile[1]-side*dx
                if (adjacent in self.maze.visited and
                        min(self.raw[name+"_front"],self.raw[name+"_rear"]) > .14):
                    lane = [(origin[0]+u*dx+side*.046*dy, origin[1]+u*dy-side*.046*dx)
                            for u in (.012,.072)] + [goal]
                    offset_probe = True
                    direct = False
                    break
        if lane:
            print("[bypass]",dest)
            deadline += 3
        while hw.time() < deadline:
            distance_left = math.dist(self.position,goal)
            if distance_left < closest-.008:
                closest,last_gain = distance_left,hw.time()
            # A planner can repeatedly rotate without ever approaching
            # the goal. Measure net progress independently of replanning.
            stalled = hw.time()-last_gain>2.2
            if self.floor.is_hole(self.rgb):
                hw.stop()
                self.tick()
                if self.floor.is_hole(self.rgb):
                    probe = (self.position[0]+.037*math.sin(self.angle),
                             self.position[1]+.037*math.cos(self.angle))
                    danger = tuple(round(v/TILE_SIZE_M) for v in probe)
                    if danger not in self.maze.visited:
                        self.maze.set_terrain(danger, "hole")
                    reason = "hole"
                    break
                continue
            # Far from a charging pad, spend less than one tile's
            # charge re-aiming at an unknown opening late in a survey.
            # A very long clear ray beside a partition justifies the
            # original manoeuvre budget, especially on the last branch.
            conserve = (economy and initial_energy<33 and not freeform
                        and max(fl,fr)<.55
                        and self.maze.terrain.get(self.pose.tile)!="swamp"
                        and math.dist(trail[0],origin)<.012)
            if (conserve and not direct and not lane and distance_left>.075
                    and initial_energy-self.energy>1.15):
                reason = "probe budget"
                break
            if (economy and distance_left>.055
                    and hw.time()-last_gain>(1.35 if conserve else 2.2)
                    and initial_energy-self.energy>(.95 if conserve else 1.4)):
                reason = "energy limit"
                break
            # A second confirming view can arrive just after leaving a
            # tile centre. Hold the straight line while still in range.
            # Keep departures from contact pads and swamp transitions
            # uninterrupted. These stops can disrupt narrow approaches.
            if (direct and not lane and self.seconds>35 and self.energy>15
                    and self.maze.terrain.get(self.pose.tile)=="floor"
                    and math.dist(self.position,origin)<.015):
                for direction in DIRECTIONS:
                    key = self.pose.tile,direction
                    codes = self.maze.wall_tokens.get(key)
                    if codes and key not in self.reported:
                        sign = tuple(a+.0544*b for a,b in zip(origin,VECTORS[direction]))
                        if math.dist(self.position,sign)<.057:
                            before = hw.time()
                            self.transmit(key,sign,next(iter(codes)))
                            deadline += hw.time()-before
                            since = hw.time()
            # A quarter-wall sign can be closest between tile centres.
            # Only pause in a clear straight lane, never during a bypass.
            if self.collecting and direct and not lane and self.seconds>25 and self.energy>15 and not self.floor.is_hole(self.rgb):
                for key,(sign,code) in list(self.reader.signs.items()):
                    if key in self.reported or math.dist(sign,self.position)>.057:
                        continue
                    if sum((a-b)*v for a,b,v in zip(sign,self.position,VECTORS[key[-1]]))<.035:
                        continue
                    before = hw.time()
                    self.transmit(key,sign,code)
                    deadline += hw.time()-before
                    since = hw.time()
                    break
            # A half-wall or box can occupy the mathematical centre. Once
            # well inside the tile, settle at the offset instead of hunting.
            remaining = math.dist(self.position, goal)
            # Free-form walls can cut across a tile centre. A reachable
            # landing with clearance is preferable to repeated realignment.
            # At low charge, don't retreat and replay a whole track
            # just to centre on a tile we've already reached safely.
            returning = (known and self.energy<13 and hw.time()-last_gain>.65
                         and "contact" not in self.maze.terrain.values())
            if remaining<.046 and (returning or
                    (freeform and stalled and not known and not direct and not lane)):
                hw.stop()
                for _ in range(3):
                    self.tick()
                if not self.floor.is_hole(self.rgb) and math.dist(self.position,goal)<.05:
                    if not known:
                        self.tracks[edge] = trail + [self.position]
                    return True
            if remaining < .006 or (remaining < .038 and
                    (hw.time()-since > .65 or hw.time() > deadline-2)):
                hw.stop()
                for _ in range(3):
                    self.tick()
                if self.floor.is_hole(self.rgb) or math.dist(self.position, goal) > .041:
                    continue
                self.tracks[edge] = trail + [self.position]
                return True
            if math.dist(trail[-1], self.position) >= .015:
                trail.append(self.position)
            if math.dist(progress, self.position) > .006:
                progress, since = self.position, hw.time()
            elif hw.time()-since > 1.1:
                reason = "stall"
                break
            # Oblique IR reflections on signs can appear inside a path the
            # chassis already traversed. Keep raw emergency stops independent.
            if known:
                for key, point in list(self.points.items()):
                    if any(math.dist(point, sample) < .039 for sample in known):
                        del self.points[key]
            front = min(self.raw["front_left"], self.raw["front_right"])
            if direct:
                if front < (.021 if remaining <= .024 else .032):
                    if remaining <= .023:
                        hw.stop()
                        self.tracks[edge] = trail + [self.position]
                        return True
                    if (dest not in self.maze.visited and .045 < remaining < .074
                            and abs(angle_difference(self.angle, self.pose.heading_index*math.pi/2)) < .1):
                        self.probe_edge(dest,trail)
                        # If the approach was visible only head-on, the
                        # obstruction can be an internal partition. Explore
                        # along it from a settled offset with an open side.
                        if ((self.pose.tile,dest) in self.reopened and dest in self.maze.visited
                                and math.dist(self.position, goal) < .053
                                and not self.floor.is_hole(self.rgb)
                                and any(min(self.raw[s+"_front"],self.raw[s+"_rear"]) > .13
                                        for s in ("left","right"))):
                            self.tracks[edge] = trail + [self.position]
                            return True
                        reason = "limited clearance"
                        break
                    direct = False
                    waypoint = None
                else:
                    waypoint = goal
            obstacles = list(self.points.values())+cap
            if lane:
                # Stop before aiming for the centre when the lane already
                # entered a corner bordered by two previously visited tiles.
                if cap and len(lane)==1 and not known:
                    ox,oy = (a-b for a,b in zip(self.position,goal))
                    if (.030 < abs(ox) < .053 and .030 < abs(oy) < .053
                            and (dest[0]+(1 if ox>0 else -1),dest[1]) in self.maze.visited
                            and (dest[0],dest[1]+(1 if oy>0 else -1)) in self.maze.visited):
                        hw.stop()
                        for _ in range(10):
                            self.tick()
                        # Check the settled offset after braking. In a
                        # straight lane allow up to 5 mm of extra travel
                        # when the forward component is still on the seam.
                        vx,vy = VECTORS[self.pose.heading]
                        def shortfall():
                            return (goal[0]-self.position[0])*vx+(goal[1]-self.position[1])*vy
                        if (shortfall() >= .054 and
                                abs(angle_difference(self.angle,self.pose.heading_index*math.pi/2))<.12):
                            for _ in range(12):
                                if (shortfall()<.050 or self.floor.is_hole(self.rgb)
                                        or min(self.raw["front_left"],self.raw["front_right"])<.025):
                                    break
                                hw.set_wheels(.65,.65)
                                self.tick()
                            hw.stop()
                            for _ in range(10):
                                self.tick()
                        if (not self.floor.is_hole(self.rgb) and
                                max(abs(a-b) for a,b in zip(self.position,goal)) < .054):
                            self.maze.visited.add(dest)
                            print("[corner entry]", dest, self.position)
                        reason = "corner"
                        break
                # The far end may be obstructed even with a clear entrance.
                # Cut back only once the entire diagonal clears the tip.
                if (cap and len(lane)==1 and remaining < .069 and clear(self.position, goal, cap)):
                    lane.clear()
                    waypoint = goal
                    hw.stop()
                    self.turn(math.atan2(goal[0]-self.position[0],goal[1]-self.position[1]))
                    direct = True
                    since = hw.time()
                    continue
                if waypoint is None or math.dist(self.position,waypoint)<.004:
                    hw.stop()
                    waypoint = lane.pop(0)
                    self.turn(math.atan2(waypoint[0]-self.position[0],waypoint[1]-self.position[1]))
                    since = hw.time()
                    if not lane:
                        direct = True
                    continue
                if offset_probe and len(lane)==1:
                    if max(abs(a-b) for a,b in zip(self.position,goal)) < .053:
                        hw.stop()
                        for _ in range(8):
                            self.tick()
                        if (not self.floor.is_hole(self.rgb) and
                                max(abs(a-b) for a,b in zip(self.position,goal)) < .054):
                            self.tracks[edge] = trail + [self.position]
                            print("[offset entry]",dest,self.position)
                            return True
                        reason = "unstable entry"
                        break
                if front < (.009 if offset_probe else .025) or not clear(self.position, waypoint, cap):
                    lane.clear()
                    waypoint = None
                    continue
            elif not direct and (waypoint is None or math.dist(self.position, waypoint) < .005 or not clear(
                    self.position, waypoint, obstacles)):
                hw.stop()
                path = route(self.position, goal, origin, obstacles,
                             freeform=freeform and hw.time()-last_gain>1.1)
                if not path and freeform and rescanned and remaining>.06:
                    holes = [centre(t) for t,kind in self.maze.terrain.items() if kind=="hole"]
                    path = diagonal_escape(self.position,goal,obstacles,holes)
                if not path:
                    if (math.dist(self.position, goal) <= .043 or
                            max(abs(a-b) for a,b in zip(self.position,goal)) <= .051):
                        self.tracks[edge] = trail + [self.position]
                        return True
                    if not rescanned and (known or max(self.raw["front_left"], self.raw["front_right"]) > .11):
                        # Recheck the footprint from both sides of the intended line.
                        rescanned = True
                        heading = math.atan2(goal[0]-self.position[0], goal[1]-self.position[1])
                        self.points.clear()
                        for offset in (-.32, .32, 0.):
                            self.turn(heading+offset)
                        since = hw.time()
                        continue
                    reason = "no clearance"
                    break
                waypoint = path[0]
                heading = math.atan2(waypoint[0]-self.position[0], waypoint[1]-self.position[1])
                self.turn(heading)
                since = hw.time()
                continue
            front = min(self.raw["front_left"], self.raw["front_right"])
            if front < (.009 if offset_probe and lane else .014):
                reason = "front stop"
                break
            dx, dy = (b-a for a,b in zip(self.position, waypoint))
            error = angle_difference(math.atan2(dx,dy), self.angle)
            speed = min(5., max(.9, math.hypot(dx,dy)*135), 1.3 if front < .055 else 5.)
            if offset_probe and front < .025:
                speed = min(speed,.65)
            if abs(error) > .23:
                speed = 0.
            correction = max(-2., min(2., 4.5*error))
            hw.set_wheels(speed+correction, speed-correction)
            self.tick()
        hw.stop()
        if reason == "stall" and math.dist(self.position, goal) < .057:
            if self.settle_after_stall(goal):
                self.tracks[edge] = trail + [self.position]
                return True
        print("[v9] blocked", dest, reason, self.position, flush=True)
        # Free a wedged wheel before trying to pivot on the contact.
        # Only back out when we advanced along the intended crossing.
        # Lateral drift from sliding against a wall needs the original
        # measured retreat path, not another blind shift along the wall.
        advance = sum((x-a)*v for x,a,v in zip(self.position,origin,VECTORS[self.pose.heading]))
        if reason == "stall" and not known and advance>.03:
            start = self.position
            for _ in range(18):
                if (self.raw["back"]<.04 or math.dist(self.position,start)>.014
                        or math.dist(self.position,origin) >= math.dist(start,origin)+.002):
                    break
                hw.set_wheels(-2.,-2.)
                self.tick()
            hw.stop()
            while len(trail)>1 and math.dist(self.position,trail[-2]) < math.dist(self.position,trail[-1]):
                trail.pop()
        self.retreat(trail, scan_edge=reason=="limited clearance" and dest in self.maze.visited)
        if (not known and edge not in self.retried and reason != "hole" and max(fl,fr) > .125
                and self.maze.terrain.get(dest) != "hole"):
            self.recheck.add((self.pose.tile,dest))
        if known and reason != "hole":
            return self.replay(known, goal)
        return False

    def replay(self, known, goal):
        """Retry a proven crossing in track order with live floor/range checks."""
        hw = self.hardware
        if math.dist(known[0], goal) < math.dist(known[-1], goal):
            known = known[::-1]
        deadline = hw.time()+15
        trail = [self.position]
        for index,target in enumerate(known):
            # A corner waypoint may be only 7 mm inside the destination.
            # A 10 mm tolerance would leave us on the wrong side of it.
            corner = min(abs(a-b) for a,b in zip(target,goal)) > .030
            tolerance = .003 if corner and index == len(known)-1 else .010
            while math.dist(self.position, target) > tolerance:
                dx, dy = (b-a for a,b in zip(self.position, target))
                desired = math.atan2(dx, dy)
                error = angle_difference(desired, self.angle)
                if hw.time() > deadline:
                    hw.stop()
                    self.retreat(trail)
                    return False
                if abs(error) > .35:
                    hw.stop()
                    self.turn(desired)
                    continue
                if (self.floor.is_hole(self.rgb) or
                        min(self.raw["front_left"],self.raw["front_right"]) < .014):
                    hw.stop()
                    self.retreat(trail)
                    return False
                if math.dist(trail[-1], self.position) > .014:
                    trail.append(self.position)
                hw.set_wheels(1.7+4*error, 1.7-4*error)
                self.tick()
            hw.stop()
        if max(abs(a-b) for a,b in zip(self.position,goal)) < .055 and not self.floor.is_hole(self.rgb):
            return True
        self.retreat(trail)
        return False

    def choose(self, tile):
        """Reserve travel to the nearest verified supply or to the start."""
        nav = self.navigator
        home = nav.route_to((0,0), tile)
        # Section 5.6.9 makes home optional. Reserve the trip only after
        # exploration, or for a short return with a potential bonus.
        if self.seconds < 12 or (self.reported and home and len(home)<=2
                                 and self.seconds < 8+5*len(home)):
            self.finishing = True
        routes = []
        for point, kind in self.maze.terrain.items():
            if kind == "contact" and point not in self.unusable:
                path = nav.route_to(point, tile)
                if path is not None:
                    routes.append((len(path), point, path))
        if self.charging and not any(p == self.charging for _,p,_ in routes):
            self.charging = None
        if routes:
            distance, station, path = min(routes)
            home_cost = 7+len(home or ())*2.7
            need_charge = self.energy < 12+distance*2.7
            if (self.charging or (not self.finishing and not distance and self.energy < 95)
                    or (need_charge and (not self.finishing or self.energy < home_cost))):
                self.charging = station
                if path:
                    return path[0]
                self.hardware.stop()
                until = self.hardware.time()+6.5
                while self.hardware.time() < until and self.energy < 99:
                    self.tick()
                self.charging = None
                if self.energy < 99:
                    self.unusable.add(tile)
                elif self.seconds > 50 + 8*len(home or ()):
                    # A recharge restores the exploration budget only
                    # when the time reserve is still comfortably intact.
                    self.finishing = False
                print("[battery]", tile, self.energy)
        # On an unpowered course there is no distant battery to save
        # for. Allow one last nearby frontier if home is out of range.
        reserve = 7
        if not routes and home and len(home)>3 and self.seconds>20:
            reserve = 4.5
            if (self.energy >= 2.95 and min(self.raw["front_left"],self.raw["front_right"])>.35
                    and nav.next_direction(tile,self.pose.heading)==self.pose.heading
                    and self.maze.neighbor(tile,self.pose.heading) not in self.maze.visited):
                reserve = 2.95 if self.seconds>60 else 4.
        self.final_straight = reserve<4 and self.energy<4
        if self.energy < reserve or (self.reported and home and len(home)<=2 and self.energy<11):
            self.finishing = True
        if self.finishing:
            return None
        direction = nav.next_direction(tile, self.pose.heading)
        # Prefer a clear opening to a grazing approach to an irregular
        # wall. Leave the uncertain frontier open for a later approach.
        # A passage alone doesn't establish irregular geometry. Keep
        # normal half-wall handling until one beam nearly touches a wall
        # while the other can see beyond the next tile.
        front = self.raw["front_left"], self.raw["front_right"]
        if tile not in self.maze.freeform:
            self.irregular_walls = False
        elif min(front)<.020 and max(front)>.18:
            self.irregular_walls = True
        if self.irregular_walls and direction == self.pose.heading and min(front)<.035:
            def clearance(side):
                return min(self.raw[side+"_front"],self.raw[side+"_rear"])
            for side in sorted(("right","left"),key=clearance,reverse=True):
                alt = self.pose.relative_direction(side)
                other = self.maze.neighbor(tile,alt)
                if (min(self.raw[side+"_front"],self.raw[side+"_rear"])>.14
                        and other not in self.maze.visited and (tile,other) not in nav.blocked
                        and self.maze.terrain.get(other)!="hole"
                        and self.maze.edge(tile,alt) not in ("wall","hole")):
                    return alt
        # Before backtracking out of a section, retry its partial openings
        # while still on the same side of any narrow connecting passage.
        if (direction is None or self.maze.neighbor(tile,direction) in self.maze.visited):
            for candidate in DIRECTIONS:
                other = self.maze.neighbor(tile,candidate)
                if ((tile,other) in self.recheck and frozenset((tile,other)) in self.partial
                        and (other not in self.maze.visited or
                             ((tile,other) in self.reopened and frozenset((tile,other)) not in self.tracks))
                        and self.maze.terrain.get(other) != "hole"
                        and self.maze.edge(tile,candidate) != "wall"):
                    self.recheck.remove((tile,other))
                    self.retried.add(frozenset((tile,other)))
                    nav.blocked.discard((tile,other))
                    nav.blocked.discard((other,tile))
                    return candidate
        if direction is None:
            self.collecting = True
        if direction is None and self.recheck:
            # One second look from a new approach after the other frontiers.
            for a,b in self.recheck:
                if b not in self.maze.visited:
                    self.retried.add(frozenset((a,b)))
                    nav.blocked.discard((a,b))
                    nav.blocked.discard((b,a))
            self.recheck.clear()
            direction = nav.next_direction(tile, self.pose.heading)
        if direction is None and self.seconds>38 and self.energy>20 and self.detours<15:
            # Off-centre reports can perturb an unproven crossing. After
            # surveying, use short side trips on verified paths only.
            options = []
            for key,(sign,code) in self.reader.signs.items():
                if key in self.reported or key in self.attempted:
                    continue
                nx,ny = VECTORS[key[-1]]
                target = tuple(round((a-.0544*n)/TILE_SIZE_M) for a,n in zip(sign,(nx,ny)))
                if math.dist(centre(target),sign)>.068:
                    continue
                path = nav.route_to(target,tile)
                if path is None or len(path)>5:
                    continue
                cost = len(path)+len(nav.route_to((0,0),target) or ())
                if self.seconds>22+cost*7 and self.energy>11+cost*3:
                    options.append((len(path),key,path))
            if options:
                _,key,path = min(options)
                self.detours += 1
                if path:
                    return path[0]
                self.report(tile)
                self.attempted.add(key)
                return self.choose(tile)
        return direction

    def explore(self):
        hw = self.hardware
        samples = []
        for _ in range(16):
            if hw.step() == -1:
                raise EOFError
            gps = hw.position()
            if gps and all(map(math.isfinite, gps)):
                samples.append(gps)
        if not samples or hw.yaw() is None:
            raise RuntimeError("startup pose unavailable")
        self.pose = TilePose(tuple(map(statistics.median, zip(*samples))))
        self.pose.start_yaw = hw.yaw()
        self.wheels = hw.wheel_positions()
        self.tick()
        self.floor.calibrate(self.rgb)
        self.maze.set_terrain((0,0), "start")
        while True:
            try:
                try:
                    return self.navigate()
                except Pinned as error:
                    hw.stop()
                    print("[pinned]", error, flush=True)
                    # Normal Erebus LoP relocates after 20 stationary seconds.
                    for _ in range(750):
                        if hw.step() == -1:
                            raise EOFError
                        while self.receiver.getQueueLength():
                            packet = self.receiver.getBytes()
                            self.receiver.nextPacket()
                            if packet == b"L":
                                raise Relocated
                    raise
            except EndMatch:
                self.finish()
                return
            except Relocated:
                self.relocalize()

    def relocalize(self):
        hw = self.hardware
        hw.stop()
        source = self.pose.tile
        target = self.maze.neighbor(source,self.pose.heading)
        if target not in self.maze.visited:
            self.navigator.blocked.add((source,target))
            self.recheck.discard((source,target))
        samples = []
        for _ in range(12):
            if hw.step() == -1:
                raise EOFError
            gps = hw.position()
            if gps and all(map(math.isfinite,gps)):
                samples.append(self.pose.tile_local_offset(gps,(0,0)))
        if len(samples) < 6:
            raise RuntimeError("no stable GPS after relocation")
        position = tuple(map(statistics.median,zip(*samples)))
        tile = tuple(round(v/TILE_SIZE_M) for v in position)
        if math.dist(position,centre(tile)) > .015:
            raise RuntimeError("relocation outside a tile centre")
        self.pose.tile = tile
        self.reverse_arrival = None
        self.previous_tile = None
        self.position = position
        self.wheels = hw.wheel_positions()
        self.angle = angle_difference(self.pose.start_yaw,hw.yaw())
        self.pose.heading_index = round(self.angle/(math.pi/2)) % 4
        self.points.clear()
        self.charging = None
        print("[relocated]",tile,flush=True)

    def reverse_corridor(self, tile, direction):
        """Back out through a surveyed straight dead end without a U-turn."""
        if (not self.maze.freeform or self.energy>55 or self.energy<12 or self.finishing
                or "contact" in self.maze.terrain.values()
                or direction != self.pose.relative_direction("back")
                or math.dist(self.position,centre(tile))>.009
                or self.raw["back"]<.26):
            return False
        # Do not back into a new tile or across an offset path.
        dest = self.maze.neighbor(tile,direction)
        edge = frozenset((tile,dest))
        track = self.tracks.get(edge,())
        dx,dy = VECTORS[direction]
        x,y = centre(tile)
        if (not track or dest not in self.maze.visited
                or self.maze.terrain.get(dest) not in ("floor","checkpoint")
                or any(abs((a-x)*dy-(b-y)*dx)>.009 for a,b in track)):
            return False
        nxt = self.maze.neighbor(dest,direction)
        # A single reverse step into a corner leaves the side sensors
        # facing the wrong way. Start only with two surveyed steps.
        if (self.reverse_arrival!=tile and
                (self.maze.edge(dest,direction)!="open" or nxt not in self.maze.visited)):
            return False
        next_dir = self.navigator.next_direction(dest,self.pose.heading)
        if (next_dir not in (self.pose.relative_direction("left"),self.pose.relative_direction("right"))
                and (self.maze.edge(dest,direction)!="open" or nxt not in self.maze.visited
                     or next_dir!=direction)):
            return False
        hw = self.hardware
        start = self.position
        until = hw.time()+3
        while hw.time()<until:
            remaining = math.dist(self.position,centre(dest))
            if remaining<.007:
                hw.stop()
                self.tick()
                self.reverse_arrival = dest
                print("[reverse corridor]",dest)
                return True
            if (self.raw["back"]<.04 or self.floor.is_hole(self.rgb)
                    or abs((self.position[0]-x)*dy-(self.position[1]-y)*dx)>.012):
                break
            speed = min(5.,remaining*135)
            error = angle_difference(self.pose.heading_index*math.pi/2,self.angle)
            hw.set_wheels(-speed+4*error,-speed-4*error)
            self.tick()
        hw.stop()
        # Restore the original tile before resuming forward planning.
        self.turn(self.pose.heading_index*math.pi/2)
        until = hw.time()+3
        while math.dist(self.position,start)>.009:
            if (hw.time()>=until or min(self.raw["front_left"],self.raw["front_right"])<.015
                    or self.floor.is_hole(self.rgb)):
                hw.stop()
                raise Pinned("cannot restore corridor position")
            hw.set_wheels(2.5,2.5)
            self.tick()
        hw.stop()
        return False

    def navigate(self):
        hw = self.hardware
        while True:
            tile = self.pose.tile
            self.maze.visited.add(tile)
            self.points.clear()
            self.turn(self.pose.heading_index*math.pi/2)
            self.observe()
            if self.previous_tile is not None:
                self.maze.enter_region(self.previous_tile,tile)
                self.previous_tile = None
            print("[v9]", round(hw.time(),2), tile, self.pose.heading, self.position, flush=True)
            direction = self.choose(tile)
            if direction is None:
                home = self.navigator.route_to((0,0), tile)
                if (not home or self.seconds < 6+4*len(home)
                        or self.energy < 3+1.6*len(home)):
                    self.finish()
                    return
                direction = home[0]
            if self.reverse_corridor(tile,direction):
                self.previous_tile = tile
                self.pose.tile = self.maze.neighbor(tile,direction)
                continue
            self.reverse_arrival = None
            # Extra centimetre-scale manoeuvres can change the next IR
            # readings at a narrow passage. Keep the first survey intact.
            # Once the battery supply is known, collect high-value rings
            # while backtracking before the route takes us out of range.
            ring_near = any(code in "FPCO" and key not in self.reported
                            and math.dist(self.position,sign)<.074
                            for key,(sign,code) in self.reader.signs.items())
            if (self.maze.neighbor(tile,direction) in self.maze.visited
                    and (self.collecting or (hw.time()>240 and self.energy>50)
                         or (ring_near and self.energy>55 and self.seconds>150
                             and "contact" in self.maze.terrain.values()
                             and len(self.maze.visited)>=15))):
                self.nearby_reports(tile)
            self.pose.heading_index = DIRECTIONS.index(direction)
            self.turn(self.pose.heading_index*math.pi/2)
            self.observe()
            if self.maze.edge(tile, direction) == "wall":
                continue
            dest = self.maze.neighbor(tile, direction)
            if self.cross(dest):
                self.maze.set_edge(tile, direction, "open", force=True)
                self.previous_tile = tile
                self.pose.advance_tile()
            else:
                self.navigator.blocked.add((tile,dest))
                self.navigator.blocked.add((dest,tile))

    def run(self):
        try:
            self.explore()
        except EOFError:
            return
        finally:
            self.hardware.stop()

    def finish(self):
        hw = self.hardware
        hw.stop()
        print("[v9]", "home" if math.dist(self.position,(0,0)) < .06 else "field exit",
              "seconds",self.seconds,"energy",self.energy,flush=True)
        self._write_map()
        self._submit_map()
        for _ in range(6):
            if hw.step()==-1:
                return
        self.emitter.send(b"E")
        hw.step()

    def _write_map(self):
        """Publish an atomic snapshot consumed by src/map_viewer.py."""
        temporary = self.map_path.with_suffix(".json.tmp")
        try:
            temporary.write_text(json.dumps(self.maze.snapshot(self.pose.tile if self.pose else None)),
                                 encoding="utf-8")
            temporary.replace(self.map_path)
        except OSError as error:
            print("[map] unable to write %s: %s" % (self.map_path, error))

    def _submit_map(self):
        """Send the official shape+CSV payload and map evaluation command."""
        emitter = self.hardware.robot.getDevice("emitter")
        if emitter is None:
            print("[map] no emitter; saved internal map only")
            return False
        matrix = self.maze.submission_matrix()
        matrix_path = Path.cwd() / "submitted_map.json"
        try:
            matrix_path.write_text(json.dumps(matrix), encoding="utf-8")
        except OSError as error:
            print("[map] unable to save submitted matrix %s: %s" % (matrix_path, error))
        print("[map] saved submitted matrix to %s" % matrix_path)
        import struct
        payload = struct.pack("2i", len(matrix), len(matrix[0]))
        payload += ",".join(value for row in matrix for value in row).encode("utf-8")
        emitter.send(payload)
        emitter.send(struct.pack("c", b"M"))
        print("[map] submitted scoring matrix rows=%d cols=%d" % (len(matrix), len(matrix[0])))
        return True


