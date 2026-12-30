"""Build a standalone HTML contact sheet of unmodified camera samples."""
from replay import frames, Replay, RingReader, MazeMap
from pathlib import Path
import base64
import math
import sys
import cv2
import numpy as np
from localization import DIRECTIONS

HEADER = """<!doctype html><meta charset="utf-8"><title>v9 camera replay</title>
<style>body{background:#101820;color:#eee;font:16px system-ui;max-width:1180px;margin:36px auto;padding:0 20px}
h1,h2{color:#8ce4d4}section{display:flex;flex-wrap:wrap;gap:12px}
figure{margin:0;padding:12px;background:#1a2934;border-radius:8px}img{width:192px;image-rendering:pixelated}
small{display:block;color:#a6c1cf}figcaption{line-height:1.55}</style>
<h1>v9 camera replay</h1><p>Recorded Webots side cameras · native 64 × 64 pixels · enlarged 3×</p>
<p>The frame shown is the one that confirmed the reading in offline replay. Rings may use colour bands from
several frames. Coordinates are relative to the starting tile, with east first and north second.
These are camera observations, not supervisor scores.</p>"""


def review(folder):
    reader = RingReader(Replay())
    maze = MazeMap()
    seen = set()
    yield '<h2>'+folder.name.removeprefix('v9_match_')+'</h2><section>'
    for t,x,y,a,side,image in frames(folder):
        reader.cameras[int(side>0)].image = image
        if side<0:
            continue
        reader.scan((x,y),a,maze,{})
        if len(maze.wall_tokens)+len(reader.signs)==len(seen):
            continue
        for key in (set(maze.wall_tokens)|set(reader.signs))-seen:
            seen.add(key)
            if len(key)==2:
                code = next(iter(maze.wall_tokens[key]))
                place = 'Tile '+str(key[0])
            else:
                point,code = reader.signs[key]
                place = 'Sign (%d, %d) mm'%tuple(round(k*1000) for k in point)
            right = (round(a/(math.pi/2))+1)%4 == DIRECTIONS.index(key[-1])
            raw = reader.cameras[int(right)].image
            bgr = np.frombuffer(raw,np.uint8).reshape(64,64,4)[:,:,:3]
            data = base64.b64encode(cv2.imencode('.png',bgr)[1]).decode()
            label = dict(H='Harmed',U='Unharmed',S='Stable').get(code,'Ring '+code)
            view = 'Right' if right else 'Left'
            yield f'<figure><img alt="{label}" src="data:image/png;base64,{data}"><figcaption>{label}<small>{place} · {key[-1]}<br>{view} · {t:.2f} s</small></figcaption></figure>'
    yield '</section>'


if __name__=='__main__':
    with Path("camera_review.html").open("w",encoding="utf-8") as out:
        print(HEADER,file=out)
        for folder in sorted(Path(sys.argv[1]).glob("v9_match_*")):
            for part in review(folder):
                print(part,file=out)
