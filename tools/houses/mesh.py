# SPDX-License-Identifier: GPL-3.0-or-later
"""The shape of one lot for the web page: a header of JSON, then vertices and indices.

``web/src/render/houseMesh.ts`` reads it. What hangs together is one thing, and is drawn whole or
not at all. Narrow things are apart from big ones, and so is what lets light through.
"""
from itertools import chain
import json
import math
import struct

import numpy as np

# How wide a big thing is at least.
BIG = .045
# As what counts all that may not go before the rest.
KEPT = .15
# Rims and ends of wires, too small to see from where a person stands.
SPECK = .0055, .1
# Round things have eight sides or more.
SMOOTH = math.cos(math.radians(50))
CLEAR = {'glass', 'screen', 'sheet'}
# Holes the page cuts out from near by. From afar it only lets light through.
HOLED = {'net'}
# Below the size of what goes on a roof piece by piece, which the page lets dissolve.
HELD = .08
ROUND = {'car', 'car glass', 'headlamp'}
# What a car's body goes on in.
BODY = ROUND | {'rubber', 'plastic'}
# As far as wheels and mirrors stand out from it.
BESIDE = .5
UNWASHED = 255
# Surfaces with a pattern, which has to begin somewhere on a level face and on a wall of several pieces.
PATTERNED = {'siding', 'facing', 'tiles', 'block', 'boards', 'deck', 'tin', 'ribs', 'seam', 'slate', 'tile', 'panel', 'iron', 'net'}
LEVEL = .985
UNLAID = -32768
RUSTY = {'tin', 'ribs', 'seam'}
# Sizes are written as steps of a twentieth of an octave from here.
LEAST = .0005
# What lies on a roof piece by piece, and the same as a pattern on one face.
COURSES = {'kawara': 'tile', 'slabs': 'slate'}
# The generator's dark face below the pieces.
BELOW = ('paint', '#2b2927')
LOWER = .01
# What faces up at least this much is part of the slope.
STANDS = .3


def pack(parts, props, outline, plants=None, off=0.):
    """Parts that are ``off`` by so many metres have nothing narrow: whatever is left in them stays."""
    origin = [sum(p[k] for p in outline)/len(outline) for k in (0, 1)]
    # What is seen through writes no depth, and a screen hangs before its glass.
    sheets = (*sorted(parts.faces.items(), key=lambda sheet: sheet[0][0] == 'screen'), *seen_from_afar(parts).items())
    kinds, inward = {}, inside_out(parts)
    points, corners, counts, about, water, walls, start = [], [], [], [], [], [], 0
    for at, (key, (own, faces)) in enumerate(sheets):
        if key in inward:
            faces = [f[::-1] if i in inward[key] else f for i, f in enumerate(faces)]
        name = ' '.join([key[0], *(k for k in key[1:] if isinstance(k, str) and k and not k.startswith('#'))])
        color = next((k for k in key[1:] if isinstance(k, str) and k.startswith('#')), None)
        rgb = [int(color[i:i+2], 16) for i in (1, 3, 5)] if color else [255, 255, 255]
        grime = next((k for k in key[1:] if isinstance(k, float)), 0.)
        own = np.fromiter(chain.from_iterable(own), float, 3*len(own)).reshape(-1, 3)
        index = np.fromiter(chain.from_iterable(faces), np.int64)
        if key[0] in ROUND and len(own):
            # Faces that meet share their corners.
            _, first, same = np.unique(np.rint(own*1e4), axis=0, return_index=True, return_inverse=True)
            index = first[same.reshape(-1)][index]
        count = np.fromiter(map(len, faces), np.int64, len(faces))
        source = np.zeros(len(faces))
        for number, shed in parts.water.get(key, {}).items():
            source[number] = np.nan if shed is None else shed[0]
        if at < len(parts.faces):
            first = sum(map(len, counts))
            walls += [(first+begin, many, wall) for begin, many, wall in getattr(parts, 'laid', {}).get(key, ())]
        points.append(own)
        corners.append(index+start)
        counts.append(count)
        water.append(source)
        about.append((len(faces), (*rgb, round(255*min(grime, 1.))), kinds.setdefault(name, len(kinds)),
                      key[0] in CLEAR and key != ('glass', 'dark') or off > 0. and key[0] in HOLED, key[0] in ROUND, of_courses(key), key == BELOW, at, key[0] in PATTERNED, key[0] in RUSTY, off == 0. and key[0] in HOLED))
        start += len(own)
    if not start:
        points, corners, counts, water, about = [np.zeros((0, 3))], [np.zeros(0, np.int64)], [np.zeros(0, np.int64)], [np.zeros(0)], [(0, (0,)*4, 0, *(False,)*4, 0, False, False, False)]
    points, corners, counts, water = (np.concatenate(each) for each in (points, corners, counts, water))
    reach = float(np.abs(points-(*origin, 0.)).max(initial=0.)) or 1.
    scale = max(.001, reach/32000, off/50)
    number = [a[0] for a in about]
    paint, kind, clear, whole, course, below, sheet, patterned, rusty, holed = (np.repeat(np.array([a[k] for a in about]), number, axis=0) for k in range(1, 11))
    faces = Faces(points, corners, counts)
    thing = things(faces, sheet, max(2e-4, reach/130000))
    size, low = extents(faces, thing)
    height = faces.points[faces.corners, 2]
    rise = np.clip(np.rint(100*(height-low[faces.of])), 0, 254)
    rise = np.where((rusty & (np.abs(faces.unit[:, 2]) < LEVEL))[faces.of], rise, 255).astype(np.int64)
    size[whole] = KEPT
    # Pieces cut small at a hip are part of the slope, and stay as long as the dark face below them.
    slope = course | below & (faces.normal[:, 2] > STANDS*faces.size)
    size[slope] = KEPT
    size[holed] = HELD
    groups = surfaces(faces, water, clear, holed, np.full_like(size, KEPT) if off else size, course, below, laid(faces, patterned, walls, origin), rise)
    size = np.clip(np.rint(20*np.log2(np.maximum(size, LEAST)/LEAST)), 0, 255)

    data = {name: vertices(points, *group, paint, kind, size, (*origin, 0.), scale) for name, group in groups.items()}
    head = {'origin': origin, 'scale': scale, 'kinds': list(kinds), 'props': [[name, *(round(x, 3) for x in at)] for name, *at in props], 'plants': plants or {},
            'groups': {name: [len(each[0]), len(each[-1])] for name, each in data.items()}}
    text = json.dumps(head).encode()
    text += b' '*(-len(text) % 4)
    return b''.join((struct.pack('<I', len(text)), text, *(part.tobytes() for each in data.values() for part in each)))


class Faces:
    """Outlines one after the other. ``normal`` is as long as twice the area."""
    def __init__(self, points, corners, counts):
        self.points, self.corners, self.counts = points, corners, counts
        self.starts = np.cumsum(counts)-counts
        self.of = np.repeat(np.arange(len(counts)), counts)
        self.next = np.arange(len(corners))+1
        self.next[self.starts+counts-1] = self.starts
        at = points[corners]
        a, b = at, at[self.next]
        self.along = b-a
        area = np.stack(((a[:, 1]-b[:, 1])*(a[:, 2]+b[:, 2]), (a[:, 2]-b[:, 2])*(a[:, 0]+b[:, 0]), (a[:, 0]-b[:, 0])*(a[:, 1]+b[:, 1])), 1)
        self.normal = self.over(np.add, area)
        self.size = np.sqrt((self.normal**2).sum(1))
        self.longest = self.over(np.maximum, np.sqrt((self.along**2).sum(1)))
        self.top, self.low = self.over(np.maximum, at[:, 2]), self.over(np.minimum, at[:, 2])
        self.unit = self.normal/np.maximum(self.size, 1e-12)[:, None]

    def over(self, what, values):
        return what.reduceat(values, self.starts) if len(self.starts) else np.zeros((0, *values.shape[1:]))


def things(faces, sheet, step):
    """For every face the number of the thing it belongs to: faces of a material that share a corner."""
    if not len(faces.counts):
        return faces.of
    place = np.rint(faces.points/step).astype(np.int64)
    place -= place.min(0)
    place = place[:, 0] << 45 | place[:, 1] << 27 | place[:, 2] << 9
    at = np.unique(place[faces.corners] | sheet[faces.of], return_inverse=True)[1].reshape(-1)
    thing = np.arange(len(faces.counts))
    while True:
        low = np.full(at.max()+1, len(thing))
        np.minimum.at(low, at, thing[faces.of])
        new = faces.over(np.minimum, low[at])
        new = np.minimum(new, new[new])
        if (new == thing).all():
            return thing
        thing = new


def extents(faces, thing):
    """For every face how wide its thing is, and how low it reaches."""
    count = len(thing)
    of, at = thing[faces.of], faces.points[faces.corners]
    high, low = np.full((count, 3), -1e9), np.full((count, 3), 1e9)
    np.maximum.at(high, of, at)
    np.minimum.at(low, of, at)
    area = np.bincount(thing, faces.size/2, count)
    # A bar as long as l and as thick as t has a surface of 4lt.
    wide = area/np.maximum(4*np.sqrt(((high-low)**2).sum(1)), 1e-9)
    return wide[thing], low[thing, 2]


def laid(faces, patterned, walls, origin):
    """For every corner its place on the pattern in millimetres, where the shader cannot tell it from the
    normal: from the start of the wall that the face was laid on, or along the longest edge of a level one."""
    count = len(faces.counts)
    begin, way = np.zeros((count, 2)), np.tile((1., 0.), (count, 1))
    level = np.abs(faces.unit[:, 2]) > LEVEL
    mine = level & patterned
    if mine.any():
        long = np.hypot(faces.along[:, 0], faces.along[:, 1])
        first = np.lexsort((-np.round(long, 4), faces.of))[faces.starts]
        way[mine] = (faces.along[first, :2]/np.maximum(long[first], 1e-9)[:, None])[mine]
        begin[mine] = faces.points[faces.corners[first], :2][mine]
    for start, many, wall in walls:
        begin[start:start+many], way[start:start+many] = wall.a[:2], wall.u[:2]
        mine[start:start+many] = patterned[start:start+many]
    flat = np.hypot(faces.unit[:, 0], faces.unit[:, 1])
    across = np.stack((-faces.unit[:, 1], faces.unit[:, 0]), 1)/np.maximum(flat, 1e-9)[:, None]
    across = np.where(level[:, None], way, across)
    across = np.concatenate((across, np.zeros((count, 1))), 1)
    up = np.where(level[:, None], np.stack((-across[:, 1], across[:, 0], across[:, 2]), 1), np.cross(faces.unit, across))
    p = faces.points[faces.corners]-np.concatenate((begin, np.zeros((count, 1))), 1)[faces.of]
    found = np.stack(((p*across[faces.of]).sum(1), (p*up[faces.of]).sum(1)), 1)
    return np.where(mine[faces.of][:, None], np.clip(np.rint(1000*found), UNLAID+1, -UNLAID-1), UNLAID).astype(np.int64)


def surfaces(faces, water, clear, holed, size, course, below, laid, rise):
    """For each group its corners as (point, normal, fall of the water, place on the pattern, height above the
    lower edge, face), and its triangles."""
    seen = faces.size > 1e-9
    thin = faces.size/2/np.maximum(faces.longest, 1e-12)
    seen &= (faces.longest >= SPECK[1]) | (thin >= SPECK[0])
    slim = (size < BIG) | holed
    if (course & seen).any() and (below & (faces.normal[:, 2] > STANDS*faces.size)).any():
        slim |= course | below & (faces.normal[:, 2] > STANDS*faces.size)
    washed = ~np.isnan(water) & (faces.top-faces.low > .02) & (np.abs(faces.unit[:, 2]) < .95)
    height = faces.points[faces.corners, 2]
    fall = np.clip(np.rint(100*(np.nan_to_num(water)[faces.of]+faces.top[faces.of]-height)), 0, UNWASHED-1)
    fall = np.where(washed[faces.of], fall, UNWASHED).astype(np.int64)
    normal = np.rint(127*rounded(faces)).astype(np.int64)
    cut = triangles(faces, np.flatnonzero(seen))
    cut = cut[np.argsort(faces.of[cut[:, 0]], kind='stable')]
    owner = faces.of[cut[:, 0]]
    found = {}
    # Corners at one place are only one where the pattern goes on.
    at = np.unique(faces.corners << 32 | (laid[:, 0]+32768) << 16 | laid[:, 1]+32768, return_inverse=True)[1].reshape(-1)
    for name, mine in (('big', ~clear & ~slim), ('narrow', ~clear & slim), ('clear', clear)):
        flat = cut[mine[owner]].reshape(-1)
        # Of corners that are the same in everything one is enough.
        same = at[flat] << 40 | rise[flat] << 32 | (normal[flat, 0]+128) << 24 | (normal[flat, 1]+128) << 16 | (normal[flat, 2]+128) << 8 | fall[flat]
        _, first, index = np.unique(same, return_index=True, return_inverse=True)
        kept = flat[first]
        found[name] = faces.corners[kept], normal[kept], fall[kept], laid[kept], rise[kept], faces.of[kept], index.reshape(-1)
    return found


def vertices(points, corner, normal, fall, laid, rise, face, index, paint, kind, size, origin, scale):
    count = len(corner)
    place, turned, about = np.zeros((count, 4), '<i2'), np.zeros((count, 4), 'i1'), np.zeros((count, 4), 'u1')
    place[:, :3] = np.rint((points[corner]-origin)/scale)
    turned[:, :3] = normal
    about[:, 0], about[:, 1], about[:, 2], about[:, 3] = kind[face], fall, rise, size[face]
    return place, turned, paint[face].reshape(count, 4).astype('u1'), about, laid.astype('<i2').reshape(count, 2), index.astype('<u4')


def of_courses(key):
    """Not what lies along the edges of a slope, which no face stands for."""
    return key[0] in COURSES and 'edge' not in key


def seen_from_afar(parts):
    """One face for the many pieces on a slope, a little below them: {key: (points, faces)}."""
    over = next((key for key in parts.faces if of_courses(key)), None)
    points, faces = parts.faces.get(BELOW, ([], []))
    found = [], []
    for f in faces if over else ():
        corners = [points[i] for i in f]
        n = normal_of(corners)
        size = math.sqrt(sum(x*x for x in n))
        if size < 1e-9 or n[2] < STANDS*size:
            continue
        found[1].append(tuple(range(len(found[0]), len(found[0])+len(f))))
        found[0].extend(tuple(x-LOWER*c/size for x, c in zip(p, n)) for p in corners)
    return {(COURSES[over[0]], *over[1:]): found} if found[1] else {}


def inside_out(parts):
    """Faces of car bodies that look inwards: seen from outside, what is behind them would show."""
    cars = [p for key, (points, _) in parts.faces.items() if key[0] == 'car' for p in points]
    if not cars:
        return {}
    x0, y0, x1, y1 = (pick(p[k] for p in cars) for pick in (min, max) for k in (0, 1))
    found = []
    for key, (points, faces) in parts.faces.items():
        if key[0] in BODY:
            near = [x0-BESIDE < p[0] < x1+BESIDE and y0-BESIDE < p[1] < y1+BESIDE for p in points]
            found += [(key, i, [points[k] for k in f]) for i, f in enumerate(faces) if near[f[0]]]
    owner = list(range(len(found)))

    def root(i):
        while owner[i] != i:
            owner[i] = owner[owner[i]]
            i = owner[i]
        return i
    at = {}
    for i, (_, _, corners) in enumerate(found):
        for p in corners:
            owner[root(i)] = root(at.setdefault(tuple(round(x*1e3) for x in p), i))
    bodies = {}
    for i, face in enumerate(found):
        bodies.setdefault(root(i), []).append(face)
    result = {}
    for body in bodies.values():
        if not any(key[0] == 'car' for key, _, _ in body):
            continue
        corners = [p for _, _, face in body for p in face]
        middle = [sum(p[k] for p in corners)/len(corners) for k in range(3)]
        if sum(n*(sum(p[k] for p in face)/len(face)-middle[k]) for _, _, face in body for k, n in enumerate(normal_of(face))) < 0:
            for key, i, _ in body:
                result.setdefault(key, set()).add(i)
    return result


def normal_of(corners):
    """As long as twice the area."""
    x = y = z = 0.
    for a, b in zip(corners, corners[1:]+corners[:1]):
        x += (a[1]-b[1])*(a[2]+b[2])
        y += (a[2]-b[2])*(a[0]+b[0])
        z += (a[0]-b[0])*(a[1]+b[1])
    return x, y, z


def rounded(faces):
    """The normal at every corner, between those of the faces that meet there in a flat angle."""
    order = np.argsort(faces.corners, kind='stable')
    _, first, many = np.unique(faces.corners[order], return_index=True, return_counts=True)
    result = faces.unit[faces.of]
    shared = np.repeat(many, many)
    here = np.flatnonzero(shared > 1)
    if not len(here):
        return result
    # Every corner with every other one at its point.
    times = shared[here]
    begin = np.repeat(np.repeat(first, many)[here], times)
    other = order[begin+np.arange(len(begin))-np.repeat(np.cumsum(times)-times, times)]
    corner = np.repeat(order[here], times)
    near = faces.of[other]
    flat = (faces.normal[near]*result[corner]).sum(1) > SMOOTH*faces.size[near]
    flat &= faces.size[near] > 1e-9
    total = np.stack([np.bincount(corner[flat], faces.normal[near[flat], k], len(result)) for k in range(3)], 1)
    size = np.sqrt((total**2).sum(1))
    met = size > 1e-9
    result[met] = total[met]/size[met, None]
    return result


def triangles(faces, wanted):
    """Corners of the triangles that fill the faces."""
    before = np.empty_like(faces.next)
    before[faces.next] = np.arange(len(before))
    turn = np.cross(faces.along[before], faces.along)
    inwards = (turn*faces.unit[faces.of]).sum(1) <= 0
    hollow = np.bincount(faces.of[inwards], minlength=len(faces.counts)) > 0
    found = [np.zeros((0, 3), np.int64)]
    for count in np.unique(faces.counts[wanted]):
        start = faces.starts[wanted[(faces.counts[wanted] == count) & (~hollow[wanted] | (count == 3))]]
        found += [np.stack((start, start+k, start+k+1), 1) for k in range(1, count-1)]
    for face in wanted[hollow[wanted] & (faces.counts[wanted] > 3)]:
        start = faces.starts[face]
        ring = [tuple(p) for p in faces.points[faces.corners[start:start+faces.counts[face]]].tolist()]
        found.append(np.array(ears(ring, faces.unit[face]))+start)
    return np.concatenate(found)


def ears(corners, normal):
    """Ears cut from a flat outline, which may turn inwards."""
    count = len(corners)
    if count == 3:
        return [(0, 1, 2)]
    drop = max(range(3), key=lambda k: abs(normal[k]))
    u, v = (k for k in range(3) if k != drop)
    flat = [(p[u], p[v]) for p in corners]
    turn = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(flat, flat[1:]+flat[:1]))
    side = 1 if turn > 0 else -1

    def left(a, b, c):
        return side*((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
    ring, result = list(range(count)), []
    while len(ring) > 3:
        for at in range(len(ring)):
            i, j, k = ring[at-1], ring[at], ring[(at+1) % len(ring)]
            a, b, c = flat[i], flat[j], flat[k]
            if left(a, b, c) > 0 and not any(
                    left(a, b, flat[m]) >= 0 and left(b, c, flat[m]) >= 0 and left(c, a, flat[m]) >= 0
                    for m in ring if m not in (i, j, k) and flat[m] not in (a, b, c)):
                break
        else:
            at = 0
        result.append((ring[at-1], ring[at], ring[(at+1) % len(ring)]))
        del ring[at]
    return [*result, tuple(ring)]
