# SPDX-License-Identifier: GPL-3.0-or-later
"""The shape of one lot for the web page: a header of JSON, then vertices and indices.

``web/src/render/houseMesh.ts`` reads it. Faces are parted into wide ones, those that let
light through, and narrow ones, which are only worth loading nearby and have a file of
their own.
"""
from array import array
import json
import math
import struct

NARROW = .06
# Rims and ends of wires, too small to see from where a person stands.
SPECK = .0055, .1
SMOOTH = math.cos(math.radians(40))
CLEAR = {'glass', 'screen', 'lace', 'sheet'}
ROUND = {'car', 'car glass', 'headlamp'}
# What a car's body goes on in.
BODY = ROUND | {'rubber', 'plastic'}
UNWASHED = 255


def pack(parts, props, outline):
    origin = [sum(p[k] for p in outline)/len(outline) for k in (0, 1)]
    reach = max((abs(p[k]-o) for points, _ in parts.faces.values() for p in points for k, o in enumerate((*origin, 0.))), default=1.)
    scale = max(.001, reach/32000)
    groups, kinds = {name: Group(origin, scale) for name in ('wide', 'narrow', 'clear')}, {}
    inward = inside_out(parts)
    for key, (points, faces) in parts.faces.items():
        if key in inward:
            faces = [f[::-1] if i in inward[key] else f for i, f in enumerate(faces)]
        name = ' '.join([key[0], *(k for k in key[1:] if isinstance(k, str) and k and not k.startswith('#'))])
        kind = kinds.setdefault(name, len(kinds))
        color = next((k for k in key[1:] if isinstance(k, str) and k.startswith('#')), None)
        rgb = [int(color[i:i+2], 16) for i in (1, 3, 5)] if color else [255, 255, 255]
        grime = next((k for k in key[1:] if isinstance(k, float)), 0.)
        paint = *rgb, round(255*min(grime, 1.))
        see_through = key[0] in CLEAR and key != ('glass', 'dark')
        if key[0] in ROUND:
            points, faces = joined(points, faces)
        flat = [normal_of([points[i] for i in f]) for f in faces]
        around = {}
        for f, n in zip(faces, flat):
            for i in f:
                around.setdefault(i, []).append(n)
        water, made = parts.water.get(key, {}), {}
        for number, (f, n) in enumerate(zip(faces, flat)):
            size = math.sqrt(sum(x*x for x in n))
            if size < 1e-9:
                continue
            corners = [points[i] for i in f]
            longest = max(math.dist(a, b) for a, b in zip(corners, corners[1:]+corners[:1]))
            if longest < SPECK[1] and size/2/longest < SPECK[0]:
                continue
            # A round body is made of strips, and would come apart without them.
            slim = size/2/longest < NARROW and key[0] not in ROUND
            group = groups['clear' if see_through else 'narrow' if slim else 'wide']
            unit = tuple(x/size for x in n)
            source, top = water.get(number, (0., False)), max(p[2] for p in corners)
            washed = source is not None and top-min(p[2] for p in corners) > .02 and abs(unit[2]) < .95
            index = []
            for i, p in zip(f, corners):
                fall = max(0, min(round(100*(source[0]+top-p[2])), UNWASHED-1)) if washed else UNWASHED
                normal = rounded(unit, around[i])
                at = id(group), i, normal, fall
                if at not in made:
                    made[at] = group.add(p, normal, paint, kind, fall)
                index.append(made[at])
            for a, b, c in triangles(corners, unit):
                group.indices.extend((index[a], index[b], index[c]))

    def file(names, **more):
        head = {'origin': origin, 'scale': scale, 'kinds': list(kinds), **more,
                'groups': {name: [len(groups[name].colors)//4, len(groups[name].indices)] for name in names}}
        text = json.dumps(head).encode()
        text += b' '*(-len(text) % 4)
        return b''.join((struct.pack('<I', len(text)), text, *(part.tobytes() for name in names for part in groups[name].data())))
    return file(('wide', 'clear'), props=props), file(('narrow',))


class Group:
    def __init__(self, origin, scale):
        self.origin, self.scale = (*origin, 0.), scale
        self.points, self.normals, self.colors, self.surfaces, self.indices = array('h'), array('b'), array('B'), array('B'), array('I')

    def add(self, p, normal, paint, kind, fall):
        self.points.extend((*(round((x-o)/self.scale) for x, o in zip(p, self.origin)), 0))
        self.normals.extend((*(round(127*x) for x in normal), 0))
        self.colors.extend(paint)
        self.surfaces.extend((kind, fall, 0, 0))
        return len(self.colors)//4-1

    def data(self):
        return self.points, self.normals, self.colors, self.surfaces, self.indices


def inside_out(parts):
    """Faces of car bodies that look inwards: seen from outside, what is behind them would show."""
    found = [(key, i, [parts.faces[key][0][k] for k in f]) for key in parts.faces if key[0] in BODY for i, f in enumerate(parts.faces[key][1])]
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


def joined(points, faces):
    """Faces that meet share their corners."""
    seen, kept, index = {}, [], []
    for p in points:
        at = tuple(round(x*1e4) for x in p)
        if at not in seen:
            seen[at] = len(kept)
            kept.append(p)
        index.append(seen[at])
    return kept, [tuple(index[i] for i in f) for f in faces]


def normal_of(corners):
    """As long as twice the area."""
    x = y = z = 0.
    for a, b in zip(corners, corners[1:]+corners[:1]):
        x += (a[1]-b[1])*(a[2]+b[2])
        y += (a[2]-b[2])*(a[0]+b[0])
        z += (a[0]-b[0])*(a[1]+b[1])
    return x, y, z


def rounded(unit, around):
    if len(around) == 1:
        return unit
    total = [0., 0., 0.]
    for n in around:
        size = math.sqrt(sum(x*x for x in n))
        if size > 1e-9 and sum(a*b for a, b in zip(n, unit)) > SMOOTH*size:
            total = [a+b for a, b in zip(total, n)]
    size = math.sqrt(sum(x*x for x in total))
    return tuple(x/size for x in total) if size > 1e-9 else unit


def triangles(corners, normal):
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
