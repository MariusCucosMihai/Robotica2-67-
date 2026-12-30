"""Run with python -m unittest from this directory. No Webots import needed."""
import math
import unittest

from floor_detection import FloorSensor, classify_floor
from localization import TilePose
from mapping import MazeMap
from navigation import FrontierNavigator, MatchClock
from planner import BEAMS, bypass, clear, integrate, route


class ReportingTests(unittest.TestCase):
    def test_no_extra_approach_after_battery_replacement(self):
        import sys
        from unittest.mock import Mock, patch
        with patch.dict(sys.modules, {"controller": Mock()}):
            from maze_controller import MazeController
        bot = Mock(finishing=False, charging=None, maze=MazeMap(),
                   position=(0.,0.), energy=100, seconds=180,
                   reported=set(), probed=set())
        bot.floor.is_hole.return_value = False
        key = (2,1,"east")
        bot.reader.signs = {key:((.0544,.030),"H")}
        bot.maze.set_terrain((0,0),"contact")
        MazeController.nearby_reports(bot,(0,0))
        bot.turn.assert_not_called()
        bot.transmit.assert_not_called()
        self.assertFalse(bot.probed)


class GeometryTests(unittest.TestCase):
    def test_swept_chassis(self):
        self.assertFalse(clear((0,0), (.12,0), [(.06,.035)]))
        self.assertTrue(clear((0,0), (.12,0), [(.06,.055)]))

    def test_narrow_door(self):
        points = [(x/100,.06) for x in (-7,-5,-3,3,5,7)]
        self.assertEqual(route((0,0), (0,.12), (0,0), points), [])

    def test_half_wall_and_mirror(self):
        for sign in (-1, 1):
            points = [(sign*i*.01,.06) for i in range(7)]
            path = route((0,0), (0,.12), (0,0), points)
            self.assertTrue(path)
            self.assertLess(path[0][0]*sign, -.04)
            for a,b in zip([(0,0)]+path, path):
                self.assertTrue(clear(a,b,points))
            self.assertLess(math.dist(path[-1], (0,.12)), .01)

    def test_partition_bypass(self):
        for side in ("left","right"):
            raw = dict.fromkeys(BEAMS,.8)
            raw["front_"+side] = .05
            lane = bypass((0,0),(0,.12),raw)
            self.assertEqual(len(lane),3)
            sign = 1 if side == "right" else -1
            tips = [(sign*i*.01,.06) for i in range(7)]
            for a,b in zip([(0,0)]+lane,lane):
                self.assertTrue(clear(a,b,tips))
            raw["right_front" if side=="left" else "left_front"] = .05
            self.assertEqual(bypass((0,0),(0,.12),raw),[])

    def test_box_at_centre(self):
        path = route((0,0), (0,.12), (0,0), [(0,.12)])
        self.assertTrue(path)
        self.assertGreaterEqual(math.dist(path[-1], (0,.12)), .042)

    def test_single_beam(self):
        raw = dict.fromkeys(BEAMS, .8)
        raw["front_left"] = .05
        points = {}
        integrate(points, (0,0), math.pi/2, raw)
        x,y = next(iter(points.values()))
        self.assertAlmostEqual(x, .055, places=3)
        self.assertAlmostEqual(y, .011)
        self.assertFalse(clear((0,0), (.12,0), points.values()))

    def test_rotation_and_gps(self):
        pose = TilePose((-.4,.31))
        for i in range(4):
            pose.start_yaw = i*math.pi/2
            x,y = pose.tile_local_offset(pose.expected_center((2,-1)))
            self.assertAlmostEqual(x,.24)
            self.assertAlmostEqual(y,-.12)


class MazeTests(unittest.TestCase):
    def test_reconsider_side_wall(self):
        maze = MazeMap()
        maze.set_edge((0,0),"north","wall")
        for i in range(5):
            maze.record_wall_segment((0,0),"north",i)
        self.assertFalse(maze.reconsider_wall((0,0),"north",(.4,.05)))
        self.assertTrue(maze.reconsider_wall((0,0),"north",(.39,.22)))
        self.assertEqual(maze.edge((0,1),"south"),"unknown")
        self.assertEqual(maze.wall_segments[(0,0),"north"],{0,4})
        maze.set_edge((0,0),"north","wall")
        maze.set_terrain((0,1),"hole")
        self.assertFalse(maze.reconsider_wall((0,0),"north",(.5,.5)))

    def test_wall_clock_budget(self):
        clock = MatchClock()
        self.assertEqual(clock.remaining(0,480,600),480)
        self.assertEqual(clock.remaining(16,464,592),464)
        self.assertEqual(clock.remaining(18,462,584),146)
        self.assertLess(clock.remaining(34,446,576),300)
        self.assertEqual(clock.remaining(35,0,575),0)

    def test_dead_end_and_disconnection(self):
        maze = MazeMap()
        nav = FrontierNavigator(maze)
        maze.visited.update([(0,0), (0,1)])
        maze.set_edge((0,0), "north", "open")
        for direction in ("north","west","east"):
            maze.set_edge((0,1), direction, "wall")
        self.assertEqual(nav.next_direction((0,1),"north"), "south")
        nav.blocked.add(((0,1),(0,0)))
        self.assertIsNone(nav.route_to((0,0),(0,1)))
        self.assertEqual(maze.edge((0,1),"south"), "open")

    def test_hole_from_another_side(self):
        maze = MazeMap()
        maze.set_terrain((0,1), "hole")
        nav = FrontierNavigator(maze)
        self.assertNotEqual(nav.next_direction((1,1),"west"), "west")

    def test_floor(self):
        floor = FloorSensor.__new__(FloorSensor)
        floor.calibrate((180,180,180))
        self.assertTrue(floor.is_hole((35,35,35)))
        for rgb in [(10,12,70),(10,60,10),(128,101,55),(180,180,180)]:
            self.assertFalse(floor.is_hole(rgb))
        self.assertEqual(classify_floor((0,152,152)), "contact")
        self.assertEqual(classify_floor((222,223,224)), "checkpoint")
        self.assertEqual(classify_floor((189,155,87)), "swamp")


if __name__ == "__main__":
    unittest.main()
