"""Millimetre capsule pre-check for WDN-1015G-1. No CAD runtime required.

Routes map wire numbers to lists of 3-D points. Obstacles are named boxes
{name: (lo, hi)} or records with name, min and max. Profile keys are plate_z,
fillet_radius and clearance_mm. All coordinates share the cabinet frame.
"""
from bisect import bisect_right
from collections import defaultdict
from functools import lru_cache
from math import acos, atan, atan2, ceil, cos, dist, floor, isfinite, sin, sqrt
from time import perf_counter


def sub(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def along(p, v, t):
    return p[0]+t*v[0], p[1]+t*v[1], p[2]+t*v[2]


def bounds(a, b):
    return (min(a[0], b[0]), min(a[1], b[1]), min(a[2], b[2]),
            max(a[0], b[0]), max(a[1], b[1]), max(a[2], b[2]))


def nearby(a, b, margin):
    return (a[0] <= b[3]+margin and b[0] <= a[3]+margin
            and a[1] <= b[4]+margin and b[1] <= a[4]+margin
            and a[2] <= b[5]+margin and b[2] <= a[5]+margin)


def segment_distance2(p, q, a, b):
    """Squared closest distance of two closed segments, including point cases."""
    u, v, w = sub(q, p), sub(b, a), sub(p, a)
    uu, vv, uv = dot(u, u), dot(v, v), dot(u, v)
    uw, vw = dot(u, w), dot(v, w)
    if vv == 0:
        s, t = min(1, max(0, -uw/uu)) if uu else 0, 0
    else:
        # |u x v|² avoids catastrophic cancellation for nearly parallel lines.
        cross = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
        den = dot(cross, cross)
        if den:
            vw_cross = (v[1]*w[2]-v[2]*w[1], v[2]*w[0]-v[0]*w[2], v[0]*w[1]-v[1]*w[0])
            s = min(1, max(0, dot(vw_cross, cross)/den))
        else:
            s = 0
        t = (uv*s+vw)/vv
        if t < 0 or t > 1:
            t = min(1, max(0, t))
            s = min(1, max(0, (uv*t-uw)/uu)) if uu else 0
    x, y, z = (w[i]+s*u[i]-t*v[i] for i in range(3))
    return x*x+y*y+z*z


def segment_box_distance2(a, b, box):
    """Minimize the piecewise quadratic point-to-box distance on [0, 1]."""
    v = sub(b, a)
    cuts = [0., 1.]
    for i, speed in enumerate(v):
        if speed:
            cuts.extend(t for face in (box[i], box[i+3])
                        if 0 < (t := (face-a[i])/speed) < 1)
    cuts.sort()
    best = float('inf')
    for lo, hi in zip(cuts, cuts[1:]):
        mid = (lo+hi)*.5
        terms = []
        for i, speed in enumerate(v):
            x = a[i]+mid*speed
            if x < box[i] or x > box[i+3]:
                terms.append((a[i]-(box[i] if x < box[i] else box[i+3]), speed))
        den = sum(vv*vv for _, vv in terms)
        t = min(hi, max(lo, -sum(k*vv for k, vv in terms)/den)) if den else lo
        best = min(best, sum((k+t*vv)**2 for k, vv in terms))
    return best


def clean(points):
    out = []
    for point in points:
        p = tuple(point)
        if len(p) != 3 or not all(map(isfinite, p)):
            raise ValueError('Invalid 3-D point')
        if out and dist(out[-1], p) < .01:
            continue
        if len(out) >= 2:
            a, b = sub(out[-1], out[-2]), sub(p, out[-1])
            if dot(a, b) > 0 and dot(a, b)**2 >= (1-1e-13)*dot(a, a)*dot(b, b):
                out.pop()
        out.append(p)
    if len(out) > 1:
        out[-1] = p  # Preserve the exact terminal after suppressing a near-duplicate.
    return out


@lru_cache(maxsize=8192)
def corner(a, b, c, radius):
    v, w = sub(b, a), sub(c, b)
    l, m = dist(a, b), dist(b, c)
    u, v = tuple(x/l for x in v), tuple(x/m for x in w)
    cosine = min(1., max(-1., dot(u, v)))
    if cosine < -1+1e-10:
        raise ValueError('Reversing corner')
    sine = sqrt(max(0., 1-cosine*cosine))
    if sine < 1e-7 or not radius:
        return 0., (b,), 0.
    trim = radius*sine/(1+cosine)
    if trim > min(l, m)+1e-8:
        raise ValueError('Insufficient fillet tangent length')
    theta = atan2(sine, cosine)
    count = max(1, ceil(theta/(2*acos(max(-1., 1-.035/radius)))))
    normal = tuple((v[i]-cosine*u[i])/sine for i in range(3))
    first = along(b, u, -trim)
    arc = [first]
    for i in range(1, count):
        t = theta*i/count
        arc.append(along(along(first, u, radius*sin(t)), normal, radius*(1-cos(t))))
    arc.append(along(b, v, trim))
    return trim, tuple(arc), radius*(1-cos(theta/(2*count)))


def pieces(points, radius):
    """Yield (box, start, end, sagitta). Inflating by sagitta encloses each arc."""
    last, previous = points[0], 0.
    for a, b, c in zip(points, points[1:], points[2:]):
        trim, arc, error = corner(a, b, c, radius)
        if previous+trim > dist(a, b)+1e-8:
            raise ValueError('Adjacent fillets overlap')
        if dist(last, arc[0]) > 1e-9:
            yield bounds(last, arc[0]), last, arc[0], 0.
        for left, right in zip(arc, arc[1:]):
            yield bounds(left, right), left, right, error
        last, previous = arc[-1], trim
    if last != points[-1]:
        yield bounds(last, points[-1]), last, points[-1], 0.


def filleted_length(points, radius):
    length = sum(dist(a, b) for a, b in zip(points, points[1:]))
    if radius:
        for a, b, c in zip(points, points[1:], points[2:]):
            trim = corner(a, b, c, radius)[0]
            length += 2*(radius*atan(trim/radius)-trim)
    return length


def finite_positive(value, allow_zero=False):
    if not isfinite(value) or value < 0 or (not allow_zero and not value):
        raise ValueError('Invalid dimension')
    return value


class Duct:
    def __init__(self, record, plate):
        dimensions = record if isinstance(record, dict) else {}
        self.pitch = finite_positive(dimensions.get('comb_pitch_mm', 10.0))
        self.slot_width = finite_positive(dimensions.get('comb_slot_width_mm', 4.0))
        offset = dimensions.get('comb_offset_mm', 0.0)
        if self.slot_width >= self.pitch or not 0 <= offset < self.pitch:
            raise ValueError('Invalid comb width or first-slot offset')
        if isinstance(record, dict):
            record = [record[k] for k in ('name', 'x', 'y', 'length', 'horizontal')]
        self.name, x, y, length, horizontal = record
        if not all(map(isfinite, (x, y, plate))):
            raise ValueError('Invalid duct placement')
        self.axis = 0 if horizontal else 1
        self.side = 1-self.axis
        self.start, self.center = (x, y) if horizontal else (y, x)
        self.end = self.start + finite_positive(length)
        self.shift = plate-12.6
        self.box = bounds(self.point(self.start, -12.5, plate),
                          self.point(self.end, 12.5, plate+40))
        self.slots = tuple(self.start+offset+self.pitch*k
                           for k in range(floor((length-offset)/self.pitch)+1))
        self.side_wall_thickness = dimensions.get('side_wall_thickness_mm')
        if self.side_wall_thickness is not None:
            finite_positive(self.side_wall_thickness, allow_zero=True)
        self.cutouts = []
        self.rebuild_solids()

    def channel_half_width(self, wire_radius):
        if self.side_wall_thickness is None:
            return 8.0
        return 12.5 - self.side_wall_thickness/2 - wire_radius - .2

    def entry_stations(self, station, wire_radius, side):
        """Usable wire centre positions through this bank, nearest first, in mm."""
        # Keep the same 0.1 mm comb-edge allowance as wall_problem. Intersect
        # the complete jacket with the opening, including half slots at cut ends.
        inset = wire_radius + .1
        key = station, wire_radius, side
        if key not in self._station_cache:
            candidates = set()
            for lo, hi in self.openings[side]:
                lo = lo+inset if lo > self.start else lo
                hi = hi-inset if hi < self.end else hi
                if lo <= hi:
                    candidates.update((lo, hi, (lo+hi)/2, min(max(station, lo), hi)))
            self._station_cache[key] = tuple(sorted(candidates, key=lambda u: (abs(u-station), u)))
        return self._station_cache[key]

    def opening_details(self, station, wire_radius, side, entry):
        """Return the number of openings skipped and the closest admissible station."""
        key = station, wire_radius, side
        if key not in self._opening_cache:
            stations = self.entry_stations(station, wire_radius, side)
            if not stations:
                return None
            near = abs(stations[0] - station)
            ties = [u for u in stations if abs(abs(u - station) - near) < 1.0e-7]
            apertures = self.openings[side]
            adjacent = [
                i
                for i, (lo, hi) in enumerate(apertures)
                if any(lo <= u <= hi for u in ties)
            ]
            self._opening_cache[key] = [
                (lo, hi, min(abs(i - j) for j in adjacent), stations[0])
                for i, (lo, hi) in enumerate(apertures)
            ]
        return next(
            (
                (skipped, nearest)
                for lo, hi, skipped, nearest in self._opening_cache[key]
                if lo - 1.0e-6 <= entry <= hi + 1.0e-6
            ),
            None,
        )

    def rebuild_solids(self):
        # Both routing candidates and collision checks use these actual apertures.
        self._opening_cache = {}
        self._station_cache = {}
        self.openings = {}
        self.solids = []
        half_thickness = (self.side_wall_thickness or 0.) / 2
        def solid(u, v, left, right, low, high):
            if v > u + 1e-9:
                self.solids.append(bounds(self.point(u, left, low+self.shift),
                                          self.point(v, right, high+self.shift)))
        for sign in (-1, 1):
            side = sign * 12.5
            intervals = [(u-self.slot_width/2, u+self.slot_width/2) for u in self.slots]
            intervals.extend((lo, hi) for bank, lo, hi in self.cutouts if bank == sign)
            openings = []
            for lo, hi in sorted(intervals):
                lo, hi = max(self.start, lo), min(self.end, hi)
                if lo >= hi:
                    continue
                if openings and openings[-1][1] >= lo:
                    openings[-1] = (openings[-1][0], max(hi, openings[-1][1]))
                else:
                    openings.append((lo, hi))
            self.openings[sign] = tuple(openings)
            for lo, hi in ((12.6, 24), (42.5, 52.6)):
                solid(self.start, self.end, side-half_thickness, side+half_thickness, lo, hi)
            cursor = self.start
            for lo, hi in openings:
                solid(cursor, lo, side-half_thickness, side+half_thickness, 24, 42.5)
                cursor = hi
            solid(cursor, self.end, side-half_thickness, side+half_thickness, 24, 42.5)
        for lo, hi in ((12.6, 14.6), (44.6, 52.6)):
            solid(self.start, self.end, -12.5, 12.5, lo, hi)

    def admits(self, station, wire_radius, side):
        openings = self.openings[side]
        i = bisect_right(openings, (station, float('inf')))-1
        inset = wire_radius + .1 - 1e-9
        if i < 0:
            return False
        lo, hi = openings[i]
        return ((lo == self.start or station >= lo+inset)
                and station <= (hi if hi == self.end else hi-inset))

    def point(self, u, offset, z):
        v = self.center+offset
        return (u, v, z) if self.axis == 0 else (v, u, z)


def apply_junction_cutouts(ducts, half_width=11.0):
    """Snap/cut breakaway comb fingers on a duct wall where a perpendicular duct's open end abuts."""
    for b in ducts:
        cuts = []
        for a in ducts:
            if a is b or a.axis == b.axis:
                continue
            if not (b.start <= a.center <= b.end):
                continue
            if abs(a.end - (b.center - 12.5)) <= 1.0:
                cuts.append((-1, max(b.start, a.center - half_width), min(b.end, a.center + half_width)))
            if abs(a.start - (b.center + 12.5)) <= 1.0:
                cuts.append((1, max(b.start, a.center - half_width), min(b.end, a.center + half_width)))
        if cuts:
            b.cutouts = cuts
            b.rebuild_solids()
    return ducts


def clip(a, b, box):
    lo, hi = 0., 1.
    for i in range(3):
        delta = b[i]-a[i]
        if not delta:
            if not box[i] <= a[i] <= box[i+3]:
                return None
        else:
            s, t = (box[i]-a[i])/delta, (box[i+3]-a[i])/delta
            lo, hi = max(lo, min(s, t)), min(hi, max(s, t))
            if lo > hi:
                return None
    return lo, hi


def obstacle_boxes(obstacles):
    records = obstacles.items() if isinstance(obstacles, dict) else obstacles
    result = []
    for rec in records:
        if isinstance(rec, dict):
            name, box = rec.get('name'), rec
        elif len(rec) == 2 and isinstance(rec[0], str):
            name, box = rec
        else:
            name, box = None, rec
        if isinstance(box, dict):
            box = box['bbox'] if 'bbox' in box else (box['min'], box['max'])
        if len(box) == 2:
            box = (*box[0], *box[1])
        if len(box) != 6 or not all(map(isfinite, box)) or any(box[i]>box[i+3] for i in range(3)):
            raise ValueError('Invalid obstacle box')
        result.append((name, tuple(box)))
    return result


def extract_device_obstacles(devices, decompose_compounds=True):
    """Extract world-frame obstacle boxes from CAD device objects.

    For multi-part assemblies (e.g. DIN-rail terminal strips whose sub-blocks
    have different lengths), decomposing ``Base.Links`` into per-subpart boxes
    sharing the device ``name`` avoids phantom obstacles in empty air beneath
    shorter sub-blocks.
    """
    obstacles = []
    items = devices.items() if isinstance(devices, dict) else devices
    for tag, dev in items:
        base = getattr(dev, 'Base', None)
        links = getattr(base, 'Links', None) if decompose_compounds else None
        if links and len(links) > 1:
            pl = getattr(dev, 'Placement', None)
            pos = getattr(pl, 'Base', None)
            ox, oy, oz = (pos.x, pos.y, pos.z) if pos is not None else (0., 0., 0.)
            for child in links:
                b = child.Shape.BoundBox
                obstacles.append({
                    'name': tag,
                    'bbox': (b.XMin+ox, b.YMin+oy, b.ZMin+oz,
                             b.XMax+ox, b.YMax+oy, b.ZMax+oz),
                })
        else:
            b = dev.Shape.BoundBox
            obstacles.append({
                'name': tag,
                'bbox': (b.XMin, b.YMin, b.ZMin, b.XMax, b.YMax, b.ZMax),
            })
    return obstacles


def padded_box(box, margin):
    return tuple(v-margin if i < 3 else v+margin for i, v in enumerate(box))


@lru_cache(maxsize=1024)
def inferred_exit(pin, box, fillet, wire_radius, duct_boxes):
    all_faces = [(abs(pin[k]-box[k if sign < 0 else k+3]), k, sign)
                 for k in (0, 1) for sign in (-1, 1)]
    # Prioritize faces the pin already lies strictly outside (e.g. crimp-terminal tail),
    # while preserving remaining faces as fallback if the primary exit is blocked by a duct.
    faces = sorted(all_faces, key=lambda f: (
        0 if f[2]*(box[f[1] if f[2] < 0 else f[1]+3]-pin[f[1]]) < -1e-6 else 1, f[0]))
    for index, (distance, axis, sign) in enumerate(faces):
        if distance > 15.:
            break
        unit = tuple(sign if i == axis else 0 for i in range(3))
        depth = sign*(box[axis if sign < 0 else axis+3]-pin[axis])
        if index and axis == faces[0][1]:
            continue  # The opposite face would run back through the housing.
        if index == 0 and depth >= 0:
            # A recessed socket must leave through its nearest face.
            return unit, depth
        # An exposed terminal can sit in the gap between a housing and a duct.
        # Use the closest face with space for its bend and insulated lead.
        tip = along(pin, unit, max(0., depth+max(6., fillet)))
        if all(clip(pin, tip, padded_box(b, wire_radius+1)) is None for b in duct_boxes):
            return unit, depth
    return None, 0.


def terminal_exit(pin, box, direction, fillet, wire_radius, duct_boxes):
    if direction is not None:
        norm = finite_positive(dot(direction, direction)**.5)
        return tuple(v/norm for v in direction), 0.
    if box is None:
        return None, 0.
    return inferred_exit(pin, box, fillet, wire_radius, duct_boxes)


def socket_segment(segments, pin, direction):
    """Only the straight tangent attached to this pin can occupy its socket."""
    if direction is None or not segments:
        return None
    for segment, reverse in ((segments[0], False), (segments[-1], True)):
        _, a, b, err = segment
        if reverse:
            a, b = b, a
        if err or a != pin:
            continue
        delta = sub(b, a)
        length = dot(delta, direction)
        if length > 0 and dist(delta, tuple(length*v for v in direction)) < 1e-7:
            return segment
    return None


def wall_problem(duct, points, segments, r, fillet, allowed, routing):
    stem_margin = 1. if routing else .5
    comb_low, comb_high = (25., 40.5) if routing else (24.5, 41.5)
    low, high = (18., 41.) if routing else (16., 42.)
    axis, normal = duct.axis, duct.side
    half_thickness = (duct.side_wall_thickness or 0.) / 2
    half_width = duct.channel_half_width(r)
    portals = []
    for a, b in zip(points, points[1:]):
        delta = b[normal]-a[normal]
        if not delta:
            continue
        for sign in (-1, 1):
            face = duct.center+sign*12.5
            t = (face-a[normal])/delta
            if not 0 <= t <= 1:
                continue
            u = a[axis]+t*(b[axis]-a[axis])
            z = a[2]+t*(b[2]-a[2])-duct.shift
            if not (duct.start <= u <= duct.end and 12.6 <= z <= 52.6):
                continue
            in_cutout = any(cs == sign and u_lo + r + 0.1 <= u <= u_hi - r - 0.1
                            for cs, u_lo, u_hi in duct.cutouts)
            if in_cutout:
                if not comb_low <= z <= comb_high:
                    return 'invalid comb crossing', along(a, sub(b, a), t)
            elif (a[axis] != b[axis] or a[2] != b[2]
                    or min(abs(face-a[normal]), abs(face-b[normal])) < fillet+stem_margin-1e-8
                    or not duct.admits(u, r, sign)
                    or not comb_low <= z <= comb_high):
                return 'invalid comb crossing', along(a, sub(b, a), t)
            portals.append((sign, u, a[2], in_cutout))
    for box, a, b, err in segments:
        if not nearby(box, duct.box, r+err+half_thickness):
            continue
        inside = clip(a, b, duct.box)
        if inside:
            if not allowed:
                return 'unassigned duct', a
            v = sub(b, a)
            ends = [along(a, v, t) for t in inside]
            for p in ends:
                if not low <= p[2]-duct.shift <= high:
                    return 'height outside safe channel', p
            for sign in (-1, 1):
                limit = duct.center+sign*half_width
                n0 = sign*(ends[0][normal]-limit)
                n1 = sign*(ends[1][normal]-limit)
                if max(n0, n1) <= 1e-8:
                    continue
                strip = ends.copy()
                if min(n0, n1) < 0:
                    inner = 0 if n0 < 0 else 1
                    strip[inner] = along(ends[0], sub(ends[1], ends[0]), n0/(n0-n1))
                in_cut = any(cs == sign and all(u_lo <= p[axis] <= u_hi and comb_low <= p[2] - duct.shift <= comb_high
                             for p in strip) for cs, u_lo, u_hi in duct.cutouts)
                if not in_cut and not any(sign == side and all(abs(p[axis]-u) <= 2 and abs(p[2]-z) <= 1
                           for p in strip) for side, u, z, _ in portals):
                    return 'outside safe lane', strip[0]
                # The design vertices can satisfy the nominal stem rule while
                # an acute fillet consumes that stem. Check the actual sweep.
                face = duct.center+sign*12.5
                if not in_cut and a[normal] != b[normal] and min(a[normal], b[normal]) <= face <= max(a[normal], b[normal]):
                    if err or a[axis] != b[axis] or a[2] != b[2]:
                        return 'bend crosses comb face', a
        # Only a near-face capsule needs physical solid checks.
        if (box[normal] > duct.center-12.5+r+err+half_thickness
                and box[normal+3] < duct.center+12.5-r-err-half_thickness
                and box[2] > 14.6+duct.shift+r+err and box[5] < 44.6+duct.shift-r-err):
            continue
        for solid in duct.solids:
            if nearby(box, solid, r+err) and segment_box_distance2(a, b, solid) < (r+err)**2:
                return 'duct solid', a
    return None


class Occupancy:
    """Broad phase over 20 mm spatial bins, followed by exact chord distances."""
    def __init__(self):
        self.cells = defaultdict(list)
        self.serial = 0

    @staticmethod
    def keys(box, margin):
        xx, yy, zz = (range(floor((box[i]-margin)/20), floor((box[i+3]+margin)/20)+1)
                      for i in range(3))
        return ((x, y, z) for x in xx for y in yy for z in zz)

    def add(self, name, segments, r):
        for box, a, b, err in segments:
            self.serial += 1
            item = self.serial, name, box, a, b, r+err
            for key in self.keys(box, r+err):
                self.cells[key].append(item)

    def release(self, name, keys):
        """Remove temporary terminal reservations from their occupied bins."""
        for key in keys:
            self.cells[key] = [item for item in self.cells[key] if item[1] != name]

    def hits(self, segments, r, clearance, first=False, ignore=None):
        found = {}
        for box, a, b, err in segments:
            pad = r+clearance+err
            seen = set()
            for key in self.keys(box, pad):
                for serial, name, other, c, d, radius in self.cells.get(key, ()):
                    if name == ignore or name in found or serial in seen or not nearby(box, other, pad+radius):
                        continue
                    seen.add(serial)
                    gap2 = segment_distance2(a, b, c, d)
                    if gap2 < (pad+radius)**2:
                        found[name] = dict(other=name, point=a, chord_distance_mm=sqrt(gap2))
                        if first:
                            return list(found.values())
        return list(found.values())


def self_intersection(segments, diameter):
    """Return the first nonlocal contact that penetrates the wire jacket."""
    cells = defaultdict(list)
    station = 0.
    for index, (box, a, b, error) in enumerate(segments):
        seen = set()
        for key in Occupancy.keys(box, diameter):
            for serial, old_box, c, d, old_error, end in cells.get(key, ()):
                # Adjacent parts of the same bend are a continuous sweep.
                if station-end < 2*diameter or serial in seen:
                    continue
                seen.add(serial)
                # The sagitta bound must leave a definite overlap. Equal
                # distances within roundoff are touching jackets.
                threshold = diameter-error-old_error-1e-8
                if (threshold > 0 and nearby(box, old_box, threshold)
                        and segment_distance2(a, b, c, d) < threshold**2):
                    return a
        station += dist(a, b)
        item = index, box, a, b, error, station
        for key in Occupancy.keys(box, 0):
            cells[key].append(item)
    return None


def geometry(points, wire, ducts, boxes, default_radius, routing=False, segments=None, *, check_self=None):
    r = finite_positive(wire['diameter'])/2
    f = finite_positive(wire.get('fillet_radius', default_radius), True)
    if segments is None:
        segments = list(pieces(points, f))
    allowed = wire.get('allowed_ducts')
    if isinstance(allowed, str):
        allowed = allowed.split('+')
    wall, obstacle = [], []
    if not segments:
        return segments, wall, obstacle
    # A circular fillet lies in the triangle of its original corner vertices.
    # Bound the whole lead once before checking individual chords and solids.
    envelope = tuple(min(v) for v in zip(*points)) + tuple(max(v) for v in zip(*points))
    margin = r + .035  # Maximum chord sagitta in corner().
    for duct in ducts:
        if not nearby(envelope, duct.box, margin+(duct.side_wall_thickness or 0.)/2):
            continue
        problem = wall_problem(duct, points, segments, r, f, allowed is None or duct.name in allowed, routing)
        if problem:
            wall.append(dict(duct=duct.name, reason=problem[0], point=problem[1]))
    duct_boxes = tuple(d.box for d in ducts)
    for name, box in boxes:
        if not nearby(envelope, box, margin):
            continue
        sockets = []
        for side, dev in (('start', 'from_device'), ('end', 'to_device')):
            pin = tuple(wire[side])
            if name is not None and wire.get(dev) is not None and name != wire[dev]:
                continue
            if not nearby(bounds(pin, pin), box, r) or segment_box_distance2(pin, pin, box) > r*r:
                continue
            direction, _ = terminal_exit(pin, box, wire.get(side+'_direction'), f, r, duct_boxes)
            sockets.append(socket_segment(segments, pin, direction))
        for segment in segments:
            bound, a, b, err = segment
            radius = r+err
            if not nearby(bound, box, radius) or any(segment is s for s in sockets):
                continue
            if segment_box_distance2(a, b, box) < radius**2:
                obstacle.append(dict(obstacle=name, point=a))
                break
    if check_self is None:
        check_self = (points[0] == tuple(wire.get('start') or ())
                      and points[-1] == tuple(wire.get('end') or ()))
    if check_self and not wall and not obstacle:
        if (point := self_intersection(segments, 2*r)) is not None:
            wall.append(dict(reason='wire self-intersection', point=point))
    return segments, wall, obstacle


def check_routes(routes, wires, ducts, obstacles=(), profile=None):
    """Check a complete harness. Missing paths, bad endpoints and unbuildable
    bends are reported under wall_collisions with a reason and no duct name.
    """
    started = perf_counter()
    profile = profile or {}
    ds = [Duct(d, profile.get('plate_z', 12.6)) for d in ducts]
    if profile.get('cut_junctions', False):
        apply_junction_cutouts(ds)
    boxes = obstacle_boxes(obstacles)
    clearance = finite_positive(profile.get('clearance_mm', .2), True)
    occ = Occupancy()
    ww, walls, obs = [], [], []
    names = set()
    for wire in wires:
        name = wire['wire_number']
        try:
            if name in names:
                raise ValueError('Duplicate wire number')
            names.add(name)
            points = clean(routes.get(name, ()))
            if (len(points) < 2 or dist(points[0], wire['start']) > 1e-7
                    or dist(points[-1], wire['end']) > 1e-7):
                raise ValueError('Missing route or wrong endpoints')
            seg, wall, obstacle = geometry(points, wire, ds, boxes, profile.get('fillet_radius', 8.), check_self=True)
            radius = wire['diameter']/2
            ww.extend(dict(wire=name, **h) for h in occ.hits(seg, radius, clearance))
            walls.extend(dict(wire=name, **h) for h in wall)
            obs.extend(dict(wire=name, **h) for h in obstacle)
            occ.add(name, seg, radius)
        except ValueError as exc:
            walls.append(dict(wire=name, reason=str(exc)))
    walls.extend(dict(wire=name, reason='Unknown route') for name in routes.keys()-names)
    return dict(passed=not (ww or walls or obs), wire_collisions=ww,
                wall_collisions=walls, obstacle_collisions=obs, elapsed_s=perf_counter()-started)
