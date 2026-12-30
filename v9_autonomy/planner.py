"""Short-range planning in the start frame. Coordinates are east, north in m."""
import heapq
import math
from config import IR_GAIN, TILE_SIZE_M

# (direction clockwise from forward in quarter turns, offset right of beam)
BEAMS = {
    "front_left": (0, -.011), "front_right": (0, .011),
    "right_front": (1, -.011), "right_rear": (1, .011),
    "left_front": (-1, .011), "left_rear": (-1, -.011), "back": (2, 0)
}
STEP = .01
RADIUS = .042  # includes the projecting sensors and tracking margin


def integrate(points, position, angle, readings):
    """Clear inconsistent oblique reflections when another ray passes through."""
    hits = []
    for name, (quarter, offset) in BEAMS.items():
        raw = readings[name]
        if raw is None:
            continue
        a = angle + quarter * math.pi / 2
        s, c = math.sin(a), math.cos(a)
        distance = .037 + raw / IR_GAIN
        for key, (x, y) in list(points.items()):
            dx, dy = x-position[0], y-position[1]
            along = dx*s + dy*c
            lateral = dx*c - dy*s - offset
            if .036 < along < distance-.012 and abs(lateral) < .007:
                del points[key]
        if raw < .39:
            hits.append((position[0] + distance*s + offset*c,
                         position[1] + distance*c - offset*s))
    for point in hits:
        points[tuple(round(x/.005) for x in point)] = point


def clear(a, b, points):
    """Minimum distance to the entire swept segment, including both ends."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx + dy*dy
    for x, y in points:
        u, v = x-a[0], y-a[1]
        t = min(1., max(0., (u*dx + v*dy)/length2)) if length2 else 0.
        if (u-t*dx)**2 + (v-t*dy)**2 < RADIUS**2:
            # When already too close, allow only motion away from contact.
            if not length2 or u*dx + v*dy >= 0:
                return False
    return True


def route(start, goal, source, points, exact=False, freeform=False):
    """A* inside the two tiles. Prefer centre, accept a reachable offset."""
    if clear(start, goal, points):
        return [goal]
    lo = [min(a,b)-TILE_SIZE_M/2+.005 for a,b in zip(source, goal)]
    hi = [max(a,b)+TILE_SIZE_M/2-.005 for a,b in zip(source, goal)]
    if freeform:
        # Permit a diagonal around a protrusion beyond the normal
        # half-width lane. Live floor sensing remains active throughout.
        for axis in (0,1):
            if source[axis]==goal[axis]:
                lo[axis] -= .035
                hi[axis] += .035
    queue = [(math.dist(start, goal), 0., start)]
    parent = {start: None}
    cost = {start: 0.}
    best, finish = math.inf, None
    while queue:
        bound, g, node = heapq.heappop(queue)
        if bound >= best:
            break
        if g > cost[node]:
            continue
        distance = math.dist(node, goal)
        if distance <= (.007 if exact else .043) and g + (1.5 if freeform else 4)*distance < best:
            best, finish = g + (1.5 if freeform else 4)*distance, node
        for i,j in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt = round(node[0]+i*STEP, 4), round(node[1]+j*STEP, 4)
            if not (lo[0] <= nxt[0] <= hi[0] and lo[1] <= nxt[1] <= hi[1]):
                continue
            ng = g + STEP*math.hypot(i,j)
            if ng >= cost.get(nxt, math.inf) or not clear(node, nxt, points):
                continue
            cost[nxt], parent[nxt] = ng, node
            heapq.heappush(queue, (ng+math.dist(nxt, goal), ng, nxt))
    path = []
    while finish is not None and finish != start:
        path.append(finish)
        finish = parent[finish]
    # Skip intermediate nodes only if the chassis clears the shortcut.
    for index, node in enumerate(path):
        if clear(start, node, points):
            return path[index::-1]
    return []

def bypass(origin, goal, raw):
    """Return a path around a half-wall end when both side rays see room."""
    left, right = raw["front_left"], raw["front_right"]
    if min(left, right) >= .092 or max(left, right) <= .13:
        return []
    side = "right" if left < right else "left"
    if min(raw[side+"_front"], raw[side+"_rear"]) < .130:
        return []
    dx,dy = (b-a for a,b in zip(origin,goal))
    sign = 1 if side == "right" else -1
    # Stay parallel at 53 mm from the tip over the entire seam. Both
    # diagonals clear the end before bending back toward the centre line.
    return [(origin[0]+u*dx+sign*.445*dy,origin[1]+u*dy-sign*.445*dx)
            for u in (.105,.895)] + [goal]


def diagonal_escape(start, goal, points, forbidden):
    """Short Area 4 visibility search around arbitrary IR returns.

    Sample headings relative to the blocked line, independent of tile axes.
    Require clearance on both legs to an interior landing before moving.
    """
    bearing = math.atan2(goal[1]-start[1],goal[0]-start[0])
    best, result = math.inf, []
    for side in (-1,1):
        for degrees in (25,40,55,70,85):
            angle = bearing+side*math.radians(degrees)
            for d in (.045,.075,.105):
                mid = start[0]+d*math.cos(angle),start[1]+d*math.sin(angle)
                if d>=best or not clear(start,mid,points):
                    continue
                for shift in (0.,.024,.04):
                    end = (goal[0]-side*shift*math.sin(bearing),
                           goal[1]+side*shift*math.cos(bearing))
                    cost = d+math.dist(mid,end)+1.4*shift
                    if cost>=best or not clear(mid,end,points):
                        continue
                    if any(min(math.dist(hit,v) for v in (start,mid,end))<.105
                           for hit in forbidden):
                        continue
                    best,result = cost,[mid,end]
    return result
