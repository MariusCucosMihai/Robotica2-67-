"""Read the verifier's compressed BGRA stream and replay the actual detector."""
from pathlib import Path
import struct
import zlib
import time
import sys
from rings import RingReader
from mapping import MazeMap

HEADER = struct.Struct("<ffffbH")


def frames(folder):
    with (Path(folder)/"frames.bin").open("rb") as stream:
        while True:
            header = stream.read(HEADER.size)
            if len(header)<HEADER.size:
                break
            t,x,y,a,side,n = HEADER.unpack(header)
            data = stream.read(n)
            if len(data)<n:
                break
            yield t,x,y,a,side,zlib.decompress(data)


class Camera:
    image = None
    def enable(self,period):
        pass
    def disable(self):
        pass
    def getImage(self):
        return self.image


class Replay:
    def getDevice(self,name):
        return Camera()


def replay(folder):
    reader = RingReader(Replay())
    maze = MazeMap()
    start = time.perf_counter()
    count = 0
    t = 0.
    for t,x,y,a,side,image in frames(folder):
        reader.cameras[int(side>0)].image = image
        if side>0:
            reader.scan((x,y),a,maze,{})
            count += 1
    elapsed = time.perf_counter()-start
    print(folder,count,"pairs",len(maze.wall_tokens)+len(reader.signs),"confirmed",round(elapsed,2),"s",
          round(t/elapsed,1) if count else 0,"x simulated time")


if __name__=="__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders",nargs="+",type=Path)
    for folder in parser.parse_args().folders:
        paths = [folder] if (folder/"frames.bin").exists() else sorted(folder.glob("v9_match_*"))
        if not paths:
            parser.error(f"No camera recordings found in {folder}")
        for path in paths:
            replay(path)
