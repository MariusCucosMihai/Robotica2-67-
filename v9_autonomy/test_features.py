"""Sensor geometry and partial-view regressions independent of Webots."""
from collections import Counter
import math
import unittest

from mapping import MazeMap
from planner import diagonal_escape, clear
from rings import RingReader
from test_rings import NoneRobot


class FeatureTests(unittest.TestCase):
    def test_curved_vertex_all_rotations(self):
        for sx,sy in ((1,1),(-1,1),(1,-1),(-1,-1)):
            maze=MazeMap()
            maze.visited.add((0,0))
            for deg in range(5,86,2):
                a=math.radians(deg)
                maze.surface[0,0].add((round(sx*27.5*math.cos(a)),round(sy*27.5*math.sin(a))))
            self.assertIn((0,0,sx,sy),maze.features()[0])
            m=maze.submission_matrix()
            self.assertEqual(m[2-2*sy][2+2*sx],"0")
            self.assertEqual(m[2-2*sy][2+sx],"1")
            self.assertEqual(m[2-sy][2+2*sx],"1")

    def test_off_grid_box_requires_two_surfaces(self):
        maze=MazeMap()
        maze.visited.add((1,1))
        maze.set_terrain((1,1),"floor")
        maze.surface[1,1].update((72,60+t) for t in range(-12,13))
        self.assertEqual(maze.features(),(set(),set()))
        maze.surface[1,1].update((60+t,72) for t in range(-12,13))
        self.assertEqual(maze.features()[1],{(1,1)})
        self.assertEqual(maze.submission_matrix()[1][3],"x")
        maze.trace_walls((.12,.12),0.,{})
        self.assertEqual(maze.submission_matrix()[1][3],"0")
        maze.set_terrain((1,1),"checkpoint")
        self.assertEqual(maze.submission_matrix()[1][3],"4")

    def test_diagonal_both_legs_and_holes(self):
        start,goal=(0.,0.),(.12,0.)
        points=[(.06,.005),(.06,.04)]
        path=diagonal_escape(start,goal,points,[])
        self.assertEqual(len(path),2)
        self.assertLess(path[0][1],0)
        self.assertTrue(clear(start,path[0],points))
        self.assertTrue(clear(*path,points))
        self.assertFalse(diagonal_escape(start,goal,points,[(.06,-.06)]))

    def test_projected_rim_recovery_vetoes_conflict(self):
        key=(1,2,"north")
        for conflict in (False,True):
            reader=RingReader(NoneRobot())
            reader.projected[key]=[Counter(c*3) for c in ("BKBYG" if conflict else "RKBYG")]
            reader.vote(key,"RKB??")
            answer=reader.vote(key,"RKB??")
            self.assertEqual(answer,None if conflict else "F")


class TraceTests(unittest.TestCase):
    def test_motion_divergence_and_camera_bytes(self):
        import device_replay
        import io
        from types import SimpleNamespace
        stream = SimpleNamespace(step=0,file=io.StringIO())
        live = SimpleNamespace(getImage=lambda:b"pixels",setVelocity=lambda v:None)
        recorder = device_replay.Device(stream,"test",live)
        recorder.getImage()
        recorder.setVelocity(1.)
        stream.file.seek(0)
        player = device_replay.Device(stream,"test")
        self.assertEqual(player.getImage(),b"pixels")
        with self.assertRaises(device_replay.Difference):
            player.setVelocity(-1.)
