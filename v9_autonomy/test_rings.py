"""Native-size crops and map preservation, independent of Webots."""
import unittest
import numpy as np

from mapping import MazeMap
from rings import RingReader, arcs, decode


class RingTests(unittest.TestCase):
    def test_partial_crops(self):
        palette = np.array([(0,0,180,255),(0,0,0,255),(180,0,0,255),
                            (0,180,180,255),(0,180,0,255),(90,90,90,255)], np.uint8)
        reader = RingReader(NoneRobot())
        y,x = np.indices((64,64))
        for cx in (-23,-19,12,16):
            band = (np.hypot(x-cx,y-42)/16.5).astype(int)
            image = palette[np.where(band<5,4-band,5)]
            bands, center, step = arcs(image.tobytes())
            self.assertLess(abs(center[0]-cx), 2)
            self.assertAlmostEqual(step,16.5,delta=.5)
            code = reader.vote("wall",bands)
        self.assertEqual(code,"F")

    def test_conflict_and_missing_data(self):
        reader = RingReader(NoneRobot())
        self.assertIsNone(reader.vote("east","RKBY?"))
        self.assertIsNone(reader.vote("west","?KBYG"))
        self.assertIsNone(reader.vote("east","BKBYG"))
        self.assertIsNone(reader.vote("east","RKBYG"))
        self.assertIsNone(arcs(bytes(64*64*4)))

    def test_solid_yellow_needs_outer_edge(self):
        for mixed in (True,False):
            reader,maze = RingReader(NoneRobot()),MazeMap()
            y,x = np.indices((64,64))
            for along in (0,0,.020,.020):
                radius = np.hypot((x-31.5)*.0174/58.6-along,(y-31.5)*.0174/58.6-.0032)
                pixels = np.full((64,64,4),130,np.uint8)
                pixels[radius<.025] = (0,207,207,255)
                if mixed:
                    pixels[(radius>.020)&(radius<.025)] = (0,207,0,255)
                key = ((0,0),"east")
                reader.sample_bands(pixels.tobytes(),(0,along),0,1,key,maze)
                if not along:
                    self.assertFalse(maze.wall_tokens)
            self.assertEqual(maze.wall_tokens.get(key),None if mixed else {"F"})

    def test_projected_offset_bands(self):
        reader,maze = RingReader(NoneRobot()),MazeMap()
        y,x = np.indices((64,64))
        palette = np.array([(0,207,0,255),(0,207,207,255),(32,30,18,255)],np.uint8)
        for along in (.030,.028,.032,.048,.050,.052):
            radius = np.hypot((x-31.5)*.0174/58.6-along+.030,(y-31.5)*.0174/58.6-.0032)
            image = palette[np.where(radius>.025,2,np.where(radius>.020,0,1))]
            reader.partition_bands(image.tobytes(),(0,along),0,1,((0,0),"east"),maze)
        self.assertEqual(maze.offset_tokens,{(2,1,"east"):"P"})

    def test_codes(self):
        for bands, code in zip(("RKBYG","KBRGG","BYRBR","RYBGG"), "FPCO"):
            self.assertEqual(decode(bands),code)
        for bands in ("KKKKK","BBBBB","?RBKG","RKBY"):
            self.assertIsNone(decode(bands))

    def test_shared_wall(self):
        maze = MazeMap()
        maze.visited.update([(0,0),(1,0)])
        maze.wall_tokens[(0,0),"east"].add("P")
        maze.record_wall_segment((1,0),"west",2)
        self.assertEqual(maze.submission_matrix()[2][4],"P")


    def test_both_faces_on_shared_wall(self):
        maze = MazeMap()
        maze.visited.update([(0,0),(1,0)])
        maze.wall_tokens[(0,0),"east"].add("H")
        maze.wall_tokens[(1,0),"west"].add("S")
        self.assertCountEqual(maze.submission_matrix()[2][4],"HS")

    def test_half_span_evidence_leaves_navigation_unchanged(self):
        maze = MazeMap()
        maze.visited.add((0,0))
        for x in (.010,.013,.024,.030,.041):
            maze.trace_walls((x,0),0,{"front_left":.05})
        self.assertEqual(maze.submission_matrix()[0],["0","0","1","1","1"])
        self.assertEqual(maze.edge((0,0),"north"),"unknown")


class NoneRobot:
    def getDevice(self,name):
        return None


class TurnTests(unittest.TestCase):
    def test_turn_through_heading(self):
        from unittest.mock import Mock, patch
        hardware = Mock()
        camera = hardware.getDevice.return_value
        camera.getImage.return_value = bytes(64*64*4)
        maze = MazeMap()
        reader = RingReader(hardware)
        # 0.18 radians is more than twice the old scan limit.
        with patch("rings.arcs",return_value=("RKBYG",(-3,42),16.5)):
            for angle in (0.,.16,.18):
                reader.scan((0,0),angle,maze,{})
        self.assertIn(((0,0),"east"),reader.turn_hits)
        self.assertEqual(maze.wall_tokens[(0,0),"east"],{"F"})
        for angle in np.linspace(.2,np.pi,35):
            reader.scan((0,0),angle,maze,{})
        camera.disable.assert_not_called()

    def test_recorded_3d_decoys_never_reach_map_or_votes(self):
        from pathlib import Path
        from unittest.mock import Mock
        import cv2
        from faces import classify, looks_like_decoy
        # Native D1R1 camera frames. Three printed faces, then five meshes
        # (omega, phi, psi, psi, omega) including two partly clipped views.
        with np.load(Path(__file__).with_name("decoy_samples.npz")) as data:
            frames = data["frames"]
        self.assertEqual(len(frames),8)
        for i,frame in enumerate(frames):
            ink = cv2.inRange(frame,(0,0,0,0),(29,29,29,255))
            x,y,w,h = cv2.boundingRect(ink)
            self.assertEqual(looks_like_decoy(ink[y:y+h,x:x+w]),i>=3)
            if i<3:
                self.assertEqual(classify(frame.tobytes())[0],"HSU"[i])
                continue
            self.assertIsNone(classify(frame.tobytes()))
            robot = Mock()
            robot.getDevice.return_value.getImage.return_value = frame.tobytes()
            reader,maze = RingReader(robot),MazeMap()
            for angle in (0,.05,.1,.15):
                reader.scan((0,0),angle,maze,{})
            self.assertFalse(reader.face_votes)
            self.assertFalse(reader.signs)
            self.assertFalse(maze.wall_tokens)
            self.assertFalse(maze.offset_tokens)

    def test_neural_net_on_native_size_faces(self):
        from faces import classify
        from train_faces import TEXTURES,CLASSES,cv2
        for label,code in zip(CLASSES,"HSU"):
            tex = cv2.imread(str(TEXTURES/f"victim_{label}_not_found.png"),0)
            image = np.full((64,64,4),150,np.uint8)
            image[8:56,8:56,:3] = cv2.resize(tex,(48,48))[:,:,None]
            self.assertEqual(classify(image.tobytes())[0],code)
            accepted = 0
            src = cv2.resize(tex,(52,52))
            for angle in range(0,360,5):
                m = cv2.getRotationMatrix2D((25.5,25.5),angle,1)
                rotated = cv2.warpAffine(src,m,(52,52),borderValue=255)
                image[6:58,6:58,:3] = rotated[:,:,None]
                result = classify(image.tobytes())
                if result:
                    self.assertEqual(result[0],code)
                    accepted += 1
            self.assertGreaterEqual(accepted,65)
        self.assertIsNone(classify(bytes(64*64*4)))


class QuarterWallTests(unittest.TestCase):
    def test_repeated_blue_green_boundaries(self):
        palette = np.array([(0,0,180,255),(0,0,0,255),(180,0,0,255),
                            (0,180,0,255),(180,0,0,255),(90,90,90,255)], np.uint8)
        y,x = np.indices((64,64))
        band = (np.hypot(x+12,y-44)/18.75).astype(int)
        image = palette[np.where(band<5,4-band,5)]
        bands,center,step = arcs(image.tobytes(),18.75)
        self.assertEqual(bands,"RKBGB")
        self.assertEqual(decode(bands),"C")

    def test_two_signs_same_wall(self):
        from unittest.mock import Mock,patch
        robot = Mock()
        robot.getDevice.return_value.getImage.return_value = bytes(64*64*4)
        maze = MazeMap()
        maze.visited.add((0,0))
        reader = RingReader(robot)
        for offset,code in ((-.03,"KBRGG"),(.03,"RKBYG")):
            with patch("rings.arcs",return_value=(code,(31.5,42),16.75)):
                for _ in range(3):
                    reader.scan((0,offset),0,maze,{})
        matrix = maze.submission_matrix()
        self.assertEqual(matrix[3][4],"P")
        self.assertEqual(matrix[1][4],"F")

    def test_cropped_chin(self):
        from faces import classify
        from train_faces import TEXTURES,cv2
        tex = cv2.imread(str(TEXTURES/"victim_unharmed_not_found.png"),0)
        image = np.full((64,64,4),150,np.uint8)
        image[8:,:,:3] = cv2.resize(tex,(72,72))[:56,4:68,None]
        self.assertEqual(classify(image.tobytes())[0],"U")

    def test_partial_side(self):
        from faces import classify
        from train_faces import TEXTURES,cv2
        tex = cv2.imread(str(TEXTURES/"victim_stable_not_found.png"),0)
        image = np.full((64,64,4),150,np.uint8)
        image[13:63,:41,:3] = cv2.resize(tex,(50,50))[:,9:,None]
        self.assertEqual(classify(image.tobytes())[0],"S")
