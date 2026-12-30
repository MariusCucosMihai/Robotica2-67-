import math
import unittest
import numpy as np
from reachability import normal, reachable


class SignAccessTests(unittest.TestCase):
    def test_wall_orientation_ignores_face_roll(self):
        np.testing.assert_allclose(normal("0 0 1 2.094"),(0,-1),atol=1e-6)
        np.testing.assert_allclose(normal(f"0 1 0 {math.pi/2}"),(-1,0),atol=1e-6)

    def test_room_mesh_changes_clearance(self):
        from pathlib import Path
        from audit_route import area4_mesh
        world=Path(__file__).resolve().parent.parent/"Erebus-27.0.0/game/worlds/world4.wbt"
        grid=np.zeros((1201,1201),np.uint8)
        area4_mesh(grid,world,world.read_text())
        self.assertTrue(grid[415,740])
        self.assertTrue(grid[260:410,970:1080].any())
        self.assertFalse(grid[:,:440].any())

    def test_sparse_tile_keeps_quadrant(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from audit_route import geometry
        with TemporaryDirectory() as folder:
            world=Path(folder)/"sparse.wbt"
            world.write_text("""DEF START_TILE halfTile {
                floor TRUE
                width 1
                height 1
                start TRUE
                tile4Walls [
                    1, 0, 0, 0
                ]
            }""")
            grid,_,start,_=geometry(world,simulation=True)
            self.assertEqual(start,(0,0))
            self.assertTrue(grid[60,90])
            self.assertFalse(grid[60,30])

    def test_sealed_section_and_hole(self):
        grid=np.zeros((121,361),np.uint8)
        grid[[0,-1],:]=1
        grid[:,[0,-1]]=1
        for sealed in (True,False):
            grid[:,120]=int(sealed)
            region=reachable(grid,{},(0,0),37)
            self.assertEqual(bool(region[60,300]),not sealed)
        self.assertFalse(reachable(grid,{(1,0):"hole"},(0,0),37)[60,300])
