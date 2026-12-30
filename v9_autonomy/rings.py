"""Read cropped Erebus targets in native 64x64 side-camera images."""
import numpy as np
import cv2
import math
from collections import Counter
from faces import classify
from config import TILE_SIZE_M
from localization import DIRECTIONS, VECTORS

PALETTE = "KRYGB"


def decode(rings):
    if len(rings) != 5 or any(c not in PALETTE for c in rings):
        return None
    score = sum(PALETTE.index(c)-2 for c in rings)
    return "FPCO"[score] if 0 <= score <= 3 else None


def arcs(image, expected=None):
    """Estimate a common centre from colour boundaries with unknown radii."""
    a = np.frombuffer(image, np.uint8).reshape(64,64,4)
    b,g,r,_ = cv2.split(a)
    hi = cv2.max(cv2.max(b,g),r)
    lo = cv2.min(cv2.min(b,g),r)
    ink = (lo < 12) & (hi > 80)
    if ink.sum() < 500:
        return None
    labels = np.select([(hi < 12), (r>80)&(g<12)&(b<12),
                        (r>80)&(g>80)&(b<12), (g>80)&(r<12)&(b<12),
                        (b>80)&(r<12)&(g<12)],range(5),-1)
    # A chord between points on the same boundary has its perpendicular
    # bisector through the centre. Use only short continuous arc segments.
    edges = []
    for axis in (0,1):
        p,q = (labels[:-1],labels[1:]) if axis==0 else (labels[:,:-1],labels[:,1:])
        y,x = np.where((p!=q)&(p>=0)&(q>=0))
        pair = np.minimum(p[y,x],q[y,x])*5+np.maximum(p[y,x],q[y,x])
        edges.extend(zip(x+.5*axis,y+.5*(1-axis),pair))
    if len(edges)<58:
        return None
    points = np.array(edges)
    # Fit concentric circles by removing each arc's mean squared radius.
    def fit(groups):
        xy = points[:,:2]
        matrix = np.column_stack((2*xy,(xy*xy).sum(axis=1)))
        residuals = []
        for key in np.unique(groups):
            group = matrix[groups==key]
            if len(group)>=10:
                residuals.append(group-group.mean(axis=0))
        if not residuals:
            return None
        m = np.vstack(residuals)
        c,_,rank,_ = np.linalg.lstsq(m[:,:2],m[:,2],rcond=None)
        return c if rank==2 else None

    center = fit(points[:,2])
    if expected is not None:
        # A-B-A rings share the same unordered colour pair. Separate the
        # inner and outer arcs before fitting their common centre.
        # Group disconnected boundaries by image connectivity instead
        # of treating equal colour pairs as a single radius.
        if len(set(points[:,2])) < 4:
            mask = np.zeros((128,128),np.uint8)
            xx,yy = (points[:,:2]*2).astype(int).T
            mask[yy,xx] = 1
            _,components = cv2.connectedComponents(cv2.dilate(mask,np.ones((3,3),np.uint8)))
            alternate = fit(components[yy,xx])
            if alternate is not None:
                center = alternate
    if center is None or np.any(abs(center-32)>85):
        return None
    d = np.linalg.norm(points[:,:2]-center,axis=1)
    # Fit the 5 mm spacing and reject unrelated edges. The outer contour
    # may be outside the image. Adjacent equal bands have no boundary.
    steps = np.arange(8.,30.,.25)
    error = abs(d[:,None]-np.clip(np.rint(d[:,None]/steps),1,4)*steps)
    losses = np.minimum(error,5).mean(axis=0)
    if expected:
        # Resolve harmonic ambiguity when the outer bands are cropped.
        losses += .14*abs(steps-expected)
    step = steps[losses.argmin()]
    if losses.min()>2.4:
        return None
    y,x = np.indices(labels.shape)
    radial = np.hypot(x-center[0], y-center[1])/step
    bands = []
    for i in range(5):
        zone = (abs(radial-(i+.5)) < .29)
        values = labels[zone]
        if len(values)<28:
            bands.append("?")
            continue
        counts = np.bincount(values[values>=0],minlength=5)
        if counts.max()<.92*len(values):
            return None
        bands.append(PALETTE[counts.argmax()])
    if bands.count("?")>2 or len(set(bands)-{"?"})<2:
        return None
    return "".join(reversed(bands)),center,step


class RingReader:
    def __init__(self, robot):
        self.cameras = [robot.getDevice("camera_"+side) for side in ("left","right")]
        self.active = set()
        self.votes = {}
        self.face_votes = {}
        self.oblique_faces = {}
        self.yellow_views = {}
        self.projected = {}
        self.turn_hits = set()
        self.previous = None
        self.signs = {}
        self.rest_pose = None
        self.idle = 0
        self.hold = False

    def scan(self, position, angle, maze, raw):
        self.hold = False
        q = round(angle/(math.pi/2))
        tile = tuple(round(v/TILE_SIZE_M) for v in position)
        x,y = (a-b*TILE_SIZE_M for a,b in zip(position,tile))
        dx,dy = VECTORS[DIRECTIONS[q%4]]
        along, lateral = x*dx+y*dy, x*dy-y*dx
        delta = angle-q*math.pi/2
        turning = self.previous is not None and abs(angle-self.previous)>.005
        self.previous = angle
        # Both cameras stay warm through intermediate headings, including
        # the middle of a U-turn when neither side IR sees the next sign.
        ready = turning or abs(along)<.059
        # Do not keep rendering identical images during radio waits,
        # charging or long stops. A turn always wakes both cameras.
        if turning or self.rest_pose is None or math.dist(position,self.rest_pose)>.002:
            self.rest_pose = position
            self.idle = 0
        else:
            self.idle += 1
        ready = ready and self.idle < 9
        sn,cs = math.sin(delta),math.cos(delta)
        for side, camera in zip((-1,1), self.cameras):
            if not camera:
                continue
            key = tile, DIRECTIONS[(q+side)%4]
            if not ready:
                if side in self.active:
                    camera.disable()
                    self.active.remove(side)
                continue
            if side not in self.active:
                camera.enable(32)
                self.active.add(side)
                continue
            if maze.wall_tokens.get(key) and abs(along)<.012 and abs(delta)<.11:
                continue
            image = camera.getImage()
            if not image or abs(delta)>.62:
                continue
            # A sign needs either coloured ink or dark facial features.
            # Reject bare walls before performing any least-squares fit.
            pixels = np.frombuffer(image,np.uint8).reshape(64,64,4)
            if cv2.countNonZero(cv2.inRange(pixels,(0,0,0,0),(12,255,255,255)))<45 and (
                    cv2.countNonZero(cv2.inRange(pixels,(0,0,0,0),(255,12,255,255)))<45):
                continue
            d = .0544-side*lateral
            depth = d*cs+side*along*sn-.037
            code = None
            expected = .293/max(.010,depth)
            self.sample_bands(image,position,angle,side,key,maze)
            self.partition_bands(image,position,angle,side,key,maze)
            result = arcs(image)
            if result is None and np.count_nonzero(pixels[:,:,0]<12)>200:
                result = arcs(image,expected)
            if result is not None:
                bands,(cx,cy),step = result
                if abs(cy-31.5-.65*step)>5:
                    continue
                z = .293/step
            else:
                face = classify(image)
                if face is None:
                    continue
                label,cx,cy,w,h = face
                z = .0156*58.6/h
                if abs(cy-31.5-58.6*.0032/z)>7:
                    continue
            # Reconstruct the measured sign centre in the local map.
            # Snap to the closest 30 mm wall cell, including internal
            # half-tile partitions. Do not mix votes from adjacent cells.
            ray = angle+side*math.pi/2
            right = (cx-31.5)*z/58.6
            nx,ny = VECTORS[key[1]]
            px = position[0]+math.sin(ray)*(.037+z)+math.cos(ray)*right
            py = position[1]+math.cos(ray)*(.037+z)-math.sin(ray)*right
            normal = round((px*nx+py*ny+.0056)/.06)*.06-.0056
            tangent = round((px*ny-py*nx)/.03)*.03
            sign = (normal*nx+tangent*ny,normal*ny-tangent*nx)
            residual = math.dist((px,py),sign)
            if residual>.012:
                # A clipped, oblique printed face may land between cells.
                # Require a second perspective and one normal inlier. Never
                # use an ambiguous tangent or bypass the 3D decoy filter.
                if (result is None and residual<.016 and abs(px*ny-py*nx-tangent)<.008
                        and abs(tangent/.03-round(tangent/.12)*4)>.5):
                    cell = (round(sign[0]/.03),round(sign[1]/.03),key[1])
                    self.oblique_faces.setdefault((cell,label),set()).add(round(angle*10))
                continue
            if abs(normal-(tile[0]*nx+tile[1]*ny)*.12-.0544)<.001 and abs(
                    tangent-(tile[0]*ny-tile[1]*nx)*.12)<.001:
                if maze.wall_tokens.get(key):
                    continue
            else:
                key = (round(sign[0]/.03),round(sign[1]/.03),key[1])
                if key in self.signs:
                    continue
            if result is not None:
                code = self.vote(key, bands)
            else:
                votes = self.face_votes.setdefault(key,Counter())
                votes[label] += 1
                if turning and len(key)==2 and sum(votes.values())==1:
                    self.hold = True
                extra = self.oblique_faces.get((key,label),())
                supported = len(extra)>=2 and max(extra)-min(extra)>=2
                if len(votes)==1 and (votes[label]>=2 or supported):
                    code = label
            if turning:
                self.turn_hits.add(key)
            if code:
                if len(key)==2:
                    maze.wall_tokens[key].add(code)
                else:
                    self.signs[key] = (sign,code)
                    maze.offset_tokens[key] = code
                print("[vision]",key,code,"turn" if key in self.turn_hits else "straight",flush=True)

    def sample_bands(self, image, position, angle, side, key, maze):
        """Project camera pixels onto an adjacent wall across several views."""
        nx,ny = VECTORS[key[1]]
        ray = angle+side*math.pi/2
        sn,cs = math.sin(ray),math.cos(ray)
        normal = .12*(key[0][0]*nx+key[0][1]*ny)+.0544
        gap = normal-position[0]*nx-position[1]*ny
        if not .048<gap<.069 or sn*nx+cs*ny<.86:
            return
        pix = np.frombuffer(image,np.uint8).reshape(64,64,4)
        b,g,r,_ = cv2.split(pix)
        yellow = (b<12)&(g>80)&(r>80)
        if yellow.sum()<500:
            return
        # Pure red, green or blue anywhere in the crop is conflicting
        # evidence, even if projection error puts it just outside the rim.
        other = (np.minimum(np.minimum(b,g),r)<12)&(np.maximum(np.maximum(b,g),r)>80)&~yellow
        if other.sum()>5:
            return
        # Project the 37 mm lens offset and horizontal rays.
        u = (np.arange(64)-31.5)/58.6
        dx,dy = sn+u*cs,cs-u*sn
        z = (gap-.037*(sn*nx+cs*ny))/(dx*nx+dy*ny)
        along = (position[0]+.037*sn+z*dx)*ny-(position[1]+.037*cs+z*dy)*nx
        height = u[:,None]*z-.0032
        for offset in (-1,0,1):
            t = (key[0][0]*ny-key[0][1]*nx)*.12+offset*.03
            if min(abs(along-t))>.024:
                continue
            rad = np.hypot(along-t,height)
            area = rad<.023
            if area.sum()<550 or yellow[area].mean()<.985:
                continue
            # A uniformly yellow crop alone cannot distinguish a hidden
            # coloured rim. Require a view of the disk against the wall.
            outer = (rad>.021)&(rad<.0235)
            outside = rad>.027
            rim = outer.sum()>120 and yellow[outer].mean()>.98 and outside.sum()>80 and yellow[outside].mean()<.1
            center = (rad<.004).sum()>100
            if not (rim or center):
                continue
            sign = normal*nx+t*ny,normal*ny-t*nx
            cell = (round(sign[0]/.03),round(sign[1]/.03),key[1]) if offset else key
            counts = self.yellow_views.setdefault(cell,[0,0])
            counts[0] += int(center)
            counts[1] += int(rim)
            if min(counts)<2 or cell in self.signs or maze.wall_tokens.get(cell):
                continue
            if offset:
                self.signs[cell] = (sign,"F")
                maze.offset_tokens[cell] = "F"
            else:
                maze.wall_tokens[cell].add("F")
            print("[vision]",cell,"F","multi",flush=True)

    def partition_bands(self, image, position, angle, side, key, maze):
        """Combine narrow samples from the middle of projected 5 mm bands."""
        nx,ny = VECTORS[key[1]]
        ray = angle+side*math.pi/2
        sn,cs = math.sin(ray),math.cos(ray)
        dot = sn*nx+cs*ny
        if dot<.91:
            return
        distance = position[0]*nx+position[1]*ny
        normal = round((distance+.061)/.06)*.06-.0056
        gap = normal-distance
        if not .048<gap<.080:
            return
        pix = np.frombuffer(image,np.uint8).reshape(64,64,4)
        b,g,r,_ = cv2.split(pix)
        if cv2.countNonZero(cv2.inRange(pix,(0,0,0,0),(12,12,12,255)))>3800:
            return
        labels = np.select([(np.maximum(np.maximum(r,b),g)<12), (r>80)&(g<12)&(b<12),
                            (r>80)&(g>80)&(b<12), (g>80)&(r<12)&(b<12),
                            (b>80)&(r<12)&(g<12)],range(5),-1)
        if (labels>0).sum()<380:
            return
        u = (np.arange(64)-31.5)/58.6
        dx,dy = sn+u*cs,cs-u*sn
        z = (gap-.037*dot)/(dx*nx+dy*ny)
        along = (position[0]+.037*sn+z*dx)*ny-(position[1]+.037*cs+z*dy)*nx
        height = u[:,None]*z-.0032
        for offset in (-1,1):
            t = (key[0][0]*ny-key[0][1]*nx)*.12+offset*.03
            sign = normal*nx+t*ny,normal*ny-t*nx
            cell = round(sign[0]/.03),round(sign[1]/.03),key[1]
            if cell in self.signs or min(abs(along-t))>.022:
                continue
            rad = np.hypot(along-t,height)
            counts = self.projected.setdefault(cell,[Counter() for _ in range(5)])
            samples = []
            for i in range(5):
                values = labels[abs(rad-(4.5-i)*.005)<.0008]
                if len(values)<28:
                    continue
                votes = np.bincount(values+1,minlength=6)
                winner = votes.argmax()
                if not winner or votes[winner]<len(values)*.96:
                    continue
                samples.append((i,PALETTE[winner-1]))
            if len(samples)<2:
                continue
            for i,label in samples:
                counts[i][label]+=1
            if any(len(v)!=1 or sum(v.values())<3 for v in counts):
                continue
            bands = "".join(next(iter(v)) for v in counts)
            code = decode(bands)
            if code and len(set(bands))>=2:
                self.signs[cell] = (sign,code)
                maze.offset_tokens[cell] = code
                print("[vision]",cell,code,"projected",flush=True)

    def vote(self, key, bands):
        counts = self.votes.setdefault(key,[Counter() for _ in range(5)])
        for c, count in zip(bands, counts):
            if c != "?":
                count[c] += 1
        if any(len(c)!=1 or sum(c.values())<2 for c in counts):
            other = self.projected.get(key)
            if not other or len(key)!=3:
                return None
            # The fitted arcs and projected samples both run outside-in.
            # Fill only missing bands with three uncontested projected
            # views and require agreement on two overlapping bands.
            if sum(bool(a and b) for a,b in zip(counts,other))<2:
                return None
            if any(len(set(a)|set(b))!=1 or
                   (sum(a.values())<2 and sum(b.values())<3)
                   for a,b in zip(counts,other)):
                return None
            counts = [a+b for a,b in zip(counts,other)]
        return decode("".join(next(iter(c)) for c in counts))
