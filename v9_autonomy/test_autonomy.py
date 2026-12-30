"""Run with python -m unittest from this directory. No Webots import needed."""
import math
import numpy  # Keep loaded while the Webots controller import is mocked.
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


class NavigationBudgetTests(unittest.TestCase):
    def setUp(self):
        import sys
        from unittest.mock import Mock, patch
        with patch.dict(sys.modules, {"controller": Mock()}):
            from maze_controller import MazeController
        self.bot = Mock(finishing=False, charging=None, maze=MazeMap(),
                        energy=60, seconds=100, irregular_walls=False,
                        reported=set(), pose=TilePose((0,0,0)))
        self.bot.navigator.route_to.return_value = ["south"]*5
        self.bot.navigator.next_direction.return_value = "north"
        self.bot.navigator.blocked = set()
        self.bot.raw = dict(front_left=.012,front_right=.3,right_front=.25,
                            right_rear=.25,left_front=.06,left_rear=.06)
        self.reverse = lambda: MazeController.reverse_corridor(self.bot,(0,5),"south")
        self.cross = lambda: MazeController.cross(self.bot,(0,1))
        self.observe = lambda: MazeController.observe(self.bot)
        self.choose = lambda: MazeController.choose(self.bot,(0,5))

    def test_clear_side_preference_requires_area_and_asymmetric_beams(self):
        self.assertEqual(self.choose(),"north")
        self.bot.maze.freeform.add((0,5))
        self.bot.raw["front_right"] = .14
        self.assertEqual(self.choose(),"north")
        self.bot.raw["front_right"] = .3
        self.assertEqual(self.choose(),"east")
        self.bot.maze.set_terrain((1,5),"hole")
        self.assertEqual(self.choose(),"north")
        self.bot.maze.freeform.clear()
        self.choose()
        self.assertFalse(self.bot.irregular_walls)

    def test_final_frontier_preserves_exit_reserve(self):
        self.bot.energy = 6
        self.assertEqual(self.choose(),"north")
        self.bot.energy = 4
        self.assertIsNone(self.choose())

    def test_off_center_reopening_uses_both_beams_and_skips_wall_drawing(self):
        bot = self.bot
        bot.position = (-.013,-.0046)
        bot.maze.set_terrain((0,0),"start")
        bot.maze.set_edge((0,0),"north","wall")
        bot.reopened, bot.partial = set(), set()
        bot.last_upload = 0
        bot.hardware.time.return_value = 0
        bot.raw.update(front_left=.414,front_right=.12)
        self.observe()
        self.assertEqual(bot.maze.edge((0,0),"north"),"wall")
        bot.raw["front_right"] = .233
        self.observe()
        self.assertEqual(bot.maze.edge((0,0),"north"),"unknown")
        self.assertIn(((0,0),(0,1)),bot.reopened)
        self.assertFalse(any(bot.maze.wall_segments.values()))

    def test_large_offset_requires_longer_rays(self):
        bot = self.bot
        bot.position = (-.0211,-.0086)
        bot.maze.set_terrain((0,0),"start")
        bot.maze.set_edge((0,0),"north","wall")
        bot.reopened, bot.partial = set(), set()
        bot.last_upload = 0
        bot.hardware.time.return_value = 0
        bot.raw.update(front_left=.436,front_right=.233)
        self.observe()
        self.assertFalse(bot.reopened)
        bot.raw["front_right"] = .438
        self.observe()
        self.assertIn(((0,0),(0,1)),bot.reopened)

    def test_clear_side_with_more_room_wins(self):
        self.bot.maze.freeform.add((0,5))
        self.bot.raw.update(left_front=.8,left_rear=.8)
        self.assertEqual(self.choose(),"west")

    def test_edge_visit_keeps_one_offset_retry_until_verified(self):
        bot = self.bot
        a,b = (0,5),(0,6)
        edge = frozenset((a,b))
        bot.maze.visited.update((a,b))
        bot.navigator.next_direction.return_value = "south"
        bot.maze.visited.add((0,4))
        bot.navigator.blocked.update(((a,b),(b,a)))
        bot.reopened = {(a,b)}
        bot.recheck = {(a,b)}
        bot.tracks = {edge:[(0.,.6),(0.,.72)]}
        bot.partial = {edge}
        bot.retried = set()
        self.assertEqual(self.choose(),"south")
        bot.tracks.clear()
        self.assertEqual(self.choose(),"north")
        self.assertIn(edge,bot.retried)
        self.assertFalse(bot.navigator.blocked)
        self.assertEqual(self.choose(),"south")

    def test_low_charge_requires_a_clear_unvisited_straight_exit(self):
        self.bot.energy = 4.2
        self.bot.raw.update(front_left=.7,front_right=.7)
        self.assertEqual(self.choose(),"north")
        self.bot.maze.visited.add((0,6))
        self.assertIsNone(self.choose())

    def stalled_crossing(self, position):
        bot = self.bot
        bot.position = (0.,0.)
        bot.angle = 0.
        bot.points = {}
        bot.raw.update(front_left=.4,front_right=.4,back=.4)
        bot.tracks = {}
        bot.reopened, bot.retried, bot.recheck = set(),set(),set()
        bot.collecting = False
        bot.floor.is_hole.return_value = False
        bot.hardware.time.return_value = 0.
        def step():
            bot.hardware.time.return_value += .032
            bot.position = position
        bot.tick.side_effect = step
        self.assertFalse(self.cross())
        bot.retreat.assert_called_once()
        return [args.args for args in bot.hardware.set_wheels.call_args_list]

    def test_forward_stall_releases_wheel_before_turning(self):
        commands = self.stalled_crossing((-.0096,.0486))
        self.assertIn((-2.,-2.),commands)

    def test_sideways_slip_retraces_only(self):
        commands = self.stalled_crossing((.0342,.0095))
        self.assertNotIn((-2.,-2.),commands)

    def test_reverse_does_not_start_at_one_tile_corner(self):
        bot = self.bot
        bot.energy = 32
        bot.maze.freeform.add((0,5))
        bot.maze.visited.update([(0,5),(0,4)])
        bot.maze.set_terrain((0,4),"floor")
        bot.raw["back"] = .36
        bot.reverse_arrival = None
        bot.position = (0.,.6)
        bot.tracks = {frozenset(bot.maze.visited):[(0.,.6),(0.,.48)]}
        bot.navigator.next_direction.return_value = "east"
        self.assertFalse(self.reverse())
        bot.hardware.set_wheels.assert_not_called()

    def test_short_return_takes_priority_at_low_charge(self):
        self.bot.energy = 6
        self.bot.navigator.route_to.return_value = ["south"]
        self.assertIsNone(self.choose())


class RegionTests(unittest.TestCase):
    def test_enter_exit_and_reverse(self):
        for colour in ("green","orange","red"):
            maze=MazeMap()
            maze.set_terrain((1,0),colour+" passage")
            maze.set_terrain((4,0),"red passage")
            for x in range(5):
                maze.enter_region((x,0),(x+1,0))
            self.assertEqual(maze.freeform,{(2,0),(3,0)})
            maze.enter_region((5,0),(4,0))
            maze.enter_region((4,0),(5,0))
            self.assertNotIn((5,0),maze.freeform)
            maze.enter_region((3,0),(4,0))
            maze.enter_region((4,0),(3,0))
            self.assertIn((3,0),maze.freeform)

    def test_three_way_passage_keeps_original_approach(self):
        maze = MazeMap()
        maze.set_terrain((0,1),"green passage")
        path = [(0,0),(0,1),(1,1),(0,1),(-1,1),(-1,2),(-1,1),(0,1),(0,0)]
        for a,b in zip(path,path[1:]):
            maze.enter_region(a,b)
        self.assertIn((-1,2),maze.freeform)
        self.assertNotIn((0,0),maze.freeform)

    def test_contradictory_passage_only_clears_connected_mask(self):
        maze = MazeMap()
        maze.freeform.update([(1,1),(2,1),(4,1)])
        maze.set_terrain((3,1),"purple passage")
        maze.set_edge((1,1),"east","open")
        maze.set_edge((2,1),"east","open")
        maze.set_edge((3,1),"east","wall")
        self.assertEqual(maze.confirmed_freeform(),{(4,1)})
        self.assertEqual(len(maze.freeform),3)

    def test_mask_includes_border_but_preserves_start(self):
        maze=MazeMap()
        maze.visited.update([(0,0),(1,0),(2,0)])
        maze.set_terrain((0,0),"start")
        maze.set_terrain((1,0),"green passage")
        maze.freeform.add((2,0))
        matrix=maze.submission_matrix()
        self.assertEqual(matrix[1][1],"5")
        self.assertEqual(matrix[1][7],"g")
        for row in matrix:
            self.assertEqual(row[8:],["*"]*5)

    def test_adjacent_regions_do_not_toggle_on_other_passages(self):
        for colour in ("purple","blue","yellow"):
            maze=MazeMap()
            maze.set_terrain((0,0),colour+" passage")
            maze.enter_region((-1,0),(0,0))
            maze.enter_region((0,0),(1,0))
            self.assertFalse(maze.freeform)

    def test_wide_detour_avoids_diagonal_tip(self):
        # A thin protrusion blocks the standard 110 mm lane.
        start,goal=(0.,0.),(.12,0.)
        points=[(.06,y/1000) for y in range(-60,26,5)]
        self.assertFalse(route(start,goal,start,points,exact=True))
        path=route(start,goal,start,points,exact=True,freeform=True)
        self.assertTrue(path)
        for a,b in zip([start]+path,path):
            self.assertTrue(clear(a,b,points))
        self.assertLess(math.dist(path[-1],goal),.008)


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
        self.assertEqual(clock.remaining(18,462,584),462)
        self.assertEqual(clock.remaining(20,460,576),144)
        self.assertLess(clock.remaining(36,444,568),300)
        self.assertEqual(clock.remaining(35,0,575),0)

    def test_freeze_is_not_an_exit_command(self):
        clock = MatchClock()
        clock.remaining(0,480,600)
        self.assertGreater(clock.remaining(.5,479,520),12)
        self.assertGreater(clock.remaining(1,479,440),12)
        self.assertGreater(clock.remaining(21,459,430),12)
        self.assertGreater(clock.remaining(41,439,420),300)
        self.assertLessEqual(clock.remaining(42,438,6),6)
        self.assertEqual(clock.remaining(43,437,0),0)

    def test_sustained_slowdown_respects_both_deadlines(self):
        clock = MatchClock()
        for i in range(60):
            t = clock.remaining(i*2,480-2*i,600-10*i)
            self.assertLessEqual(t,min(480-2*i,600-10*i))
        self.assertAlmostEqual(t,2.)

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
