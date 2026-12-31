"""The pictures of what house surfaces are made of: python tools/house_patterns.py

A pattern is one piece with its joints, or as many courses as it takes to come round again. A grain is
the fine skin, about a hand's reach wide. Neither holds unevenness that would show as a repeat from
afar. ``web/src/render/housePatterns.ts`` reads them, and the table in ``houseSurface.ts`` lays them.

Each has a shade that multiplies the paint, a mask of where the second colour shows, and how the
surface leans along x and y, as grey pictures side by side.
"""
import json
from math import gcd
from pathlib import Path

import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parents[1]/'web/src/assets/houses'
PATTERN_PX, GRAIN_PX = 256, 512
# What a value of 255 stands for. The page reads both from the list.
MOST_SHADE, MOST_LEAN = 2., 2.
LAP = .455


def smooth(low, high, x):
    t = np.clip((x-low)/(high-low), 0, 1)
    return t*t*(3-2*t)


def mix(a, b, t):
    return a+(b-a)*t


class Sheet:
    """A square picture of ``width`` by ``height`` metres that meets itself on all sides."""
    def __init__(self, px, width, height):
        self.px, self.width, self.height = px, width, height
        self.v, self.u = (np.mgrid[0:px, 0:px]+.5)/px
        self.x, self.y = self.u*width, self.v*height

    def noise(self, per_metre, seed):
        """Value noise turned against the sides of the picture, or its rows would line up with them."""
        cells = per_metre*self.width
        a, b = max(1, round(.8*cells)), max(1, round(.6*cells))
        while gcd(a, b) > 1:
            b += 1
        many = a*a+b*b
        step = -b*pow(a, -1, many) % many if many > 1 else 0
        value = np.random.default_rng(seed).random(many)
        return self.between(a*self.u+b*self.v, a*self.v-b*self.u, lambda i, j: value[(i+step*j) % many])

    def streaks(self, along, across, seed):
        many = max(1, round(along*self.width)), max(1, round(across*self.height))
        value = np.random.default_rng(seed).random(many)
        return self.between(self.u*many[0], self.v*many[1], lambda i, j: value[i % many[0], j % many[1]])

    @staticmethod
    def between(x, y, value):
        i, j = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
        s, t = smooth(0, 1, x-i), smooth(0, 1, y-j)
        return mix(mix(value(i, j), value(i+1, j), s), mix(value(i, j+1), value(i+1, j+1), s), t)

    def layered(self, per_metre, seed, layers=4):
        parts = [(.5**k, self.noise(per_metre*2**k, seed+k)) for k in range(layers)]
        return sum(w*n for w, n in parts)/sum(w for w, _ in parts)

    def stones(self, per_metre, seed):
        """Crushed stones side by side: how light each is, how far it is to the gap, how it tips."""
        many = round(per_metre*self.width)
        x, y = self.u*many, self.v*many
        own = np.random.default_rng(seed).random((5, many, many))
        near, second, light, tip = (np.full(x.shape, v) for v in (9., 9., .5, 0.))
        for dj in (-1, 0, 1):
            for di in (-1, 0, 1):
                i, j = np.floor(x).astype(int)+di, np.floor(y).astype(int)+dj
                shade, px, py, tx, ty = own[:, i % many, j % many]
                dx, dy = i+px-x, j+py-y
                far = np.maximum(abs(dx*.8+dy*(shade-.5)), abs(dy))+.35*np.hypot(dx, dy)
                first = far < near
                second = np.where(first, near, np.minimum(second, far))
                near, light = np.where(first, far, near), np.where(first, shade, light)
                tip = np.where(first, dx*(tx-.5)+dy*(ty-.5), tip)
        return light, smooth(0, .6, second-near), tip

    def line(self, at, every, half):
        pixel = (self.width if at is self.x else self.height)/self.px
        off = abs((at/every+.5) % 1-.5)*every
        return np.clip((half-off)/pixel+.5, 0, 1)

    def joints(self, width, height, gap):
        return np.maximum(self.line(self.x, width, gap/2), self.line(self.y, height, gap/2))

    def lean(self, height):
        return tuple((np.roll(height, -1, axis)-np.roll(height, 1, axis))*self.px/2/size
                     for axis, size in ((1, self.width), (0, self.height)))


def patterns():
    def made(name, width, height, draw, rows=1, shift=0.):
        sheet = Sheet(PATTERN_PX, width, height)
        found = draw(sheet)
        lean = sheet.lean(found.get('height', np.zeros_like(sheet.x)))
        tilt = found.get('tilt', (0., 0.))
        return name, {'width': width, 'height': height, 'rows': rows, 'shift': shift}, (
            found.get('shade', 1.), found.get('mask', 0.), lean[0]+tilt[0], lean[1]+tilt[1])

    def siding(name, width, rows, gap):
        def draw(s):
            joint, lap = s.joints(width, LAP/rows, gap), s.line(s.y, LAP, .0025)
            return {'mask': np.maximum(.9*joint, .8*lap), 'height': -.0035*np.maximum(joint, lap)}
        return made(name, width, LAP, draw, rows, .5)

    def lap(s):
        line = s.line(s.y, LAP, .0025)
        return {'mask': .8*line, 'height': -.0035*line}

    def lines(s):
        cut = smooth(.36, .46, abs(s.y/LAP*20 % 1-.5))
        return {**lap(s), 'shade': 1-.35*cut, 'height': -.003*cut-.0035*s.line(s.y, LAP, .0025)}

    def course(s, height, drop, gap):
        return {'mask': np.minimum(.35*s.line(s.x, s.width, gap/2)+.65*s.line(s.y, height, .006), 1), 'tilt': (0., -drop/height)}

    def wave(s):
        turn = 2*np.pi*s.u
        found = course(s, s.height, .014, .003)
        return {**found, 'shade': .8+.2*np.sin(turn), 'tilt': (.014*2*np.pi/s.width*np.cos(turn), found['tilt'][1])}

    def ribs(s):
        return {'shade': 1-.42*s.line(s.x, s.width, .008), 'height': .006*np.clip((.011-abs((s.u+.5) % 1-.5)*s.width)/.006, 0, 1)}

    def folds(s):
        # Cloth gathers in folds of unlike width.
        turn = 2*np.pi*(4*s.u+.35*np.sin(2*np.pi*s.u)+.2*np.sin(4*np.pi*s.u+1))
        return {'shade': .91+.09*np.sin(turn)}

    def cut(gap, deep):
        return lambda s: {'mask': s.joints(s.width, s.height, gap), 'height': -deep*s.joints(s.width, s.height, gap)}

    return [
        made('lap', LAP, LAP, lap),
        made('lines', LAP, LAP, lines),
        siding('small tiles', .2275, 10, .004),
        siding('bricks', .21, 7, .007),
        siding('stacked stone', .26, 13, .003),
        siding('planks', 1.82, 3, .004),
        made('panels', .606, 3.03, cut(.012, .0035)),
        made('facing bricks', .237, .07, cut(.007, .004), shift=.5),
        made('facing squares', .0975, .0475, cut(.004, .004)),
        made('boards', 1.82, .18, lambda s: {'mask': s.line(s.y, .18, .006), 'tilt': (0., -.010/.18)}, shift=.37),
        made('slates', .455, .182, lambda s: course(s, .182, .006, .003), shift=.5),
        made('roof tiles', .3, .28, wave),
        made('blocks', .4, .2, cut(.008, .006)),
        made('floor tiles', .3, .3, cut(.005, .003)),
        made('cells', .16, .16, cut(.003, 0.)),
        made('ribs', .06, .06, ribs),
        made('bars', .035, .035, lambda s: {'mask': s.line(s.x, .035, .007)}),
        made('net', .018, .018, lambda s: {'mask': 1.-(abs(s.u-.5) < .34)*(abs(s.v-.5) < .34)}),
        made('folds', LAP, LAP, folds),
    ]


def grains():
    def made(name, width, draw, height=None):
        sheet = Sheet(GRAIN_PX, width, height or width)
        shade, mask, rise = draw(sheet)
        return name, {'width': sheet.width, 'height': sheet.height}, (shade, mask, *sheet.lean(rise))

    def lumps(s):
        # Thrown on in lumps and pressed a little: dust stays between them.
        lump = smooth(.36, .62, s.noise(62, 1))
        return 1., 1-lump, .005*lump+.0015*s.noise(150, 2)

    def wood(s):
        grown = .75*s.streaks(2.5, 60, 1)+.25*s.streaks(6, 150, 2)
        return mix(.6, 1.4, grown), 0., 0*grown

    def soft(s):
        return mix(.62, 1, smooth(.42, .62, s.noise(9, 1))), 0., .012*s.layered(9, 5)

    def gravel(s):
        light, laid, tip = s.stones(42, 1)
        small, between, tilt = s.stones(95, 2)
        big = (light > .4) & (laid > .12)
        lit = np.where(big, light*7 % 1, small)
        deep = np.where(big, laid, .8*between)
        return mix(.62, 1.38, lit)*mix(.42, 1.15, np.sqrt(deep)), 0., np.where(big, .006*laid+.028*tip/42*10, .003*between+.010*tilt/95*10)

    def earth(s):
        clods = s.layered(11, 1)
        return mix(.74, 1.26, .5*s.noise(30, 9)+.5*smooth(.3, .7, clods)), .5*smooth(.80, .90, s.noise(90, 11)), .012*clods+.003*s.noise(60, 12)

    def stones(s):
        shade = (1+.26*(s.noise(47, 1)-.5)+.10*(s.noise(19, 2)-.5))*mix(.78, 1.22, s.noise(95, 3))
        return shade*(1-.35*smooth(.76, .92, s.noise(180, 5))), .25*smooth(.76, .90, s.noise(210, 4)), 0*shade

    def none(s):
        return 0*s.x

    return [
        made('flat', .6, lambda s: (1., 0., none(s))),
        made('cast', .6, lambda s: (1., 0., .0016*s.noise(55, 1))),
        made('mortar', .6, lambda s: (mix(.80, 1.06, s.noise(150, 1)), 0., .0045*s.noise(120, 2)+.003*s.noise(45, 3))),
        made('hewn', .6, lambda s: (mix(.80, 1.12, s.noise(24, 1))*mix(.9, 1.06, s.noise(150, 2)), 0., .003*s.noise(60, 3))),
        made('concrete', .6, lambda s: (mix(.80, 1.05, s.noise(150, 1))*(1-.35*smooth(.80, .92, s.noise(60, 2))), 0., .002*s.noise(150, 3))),
        made('porous', .6, lambda s: (mix(.72, 1.15, s.noise(170, 1))*mix(.85, 1.1, s.noise(60, 2)), 0., .0035*s.noise(110, 3))),
        made('fine', .6, lambda s: (mix(.92, 1.07, s.noise(150, 1)), 0., none(s))),
        made('lumps', .6, lumps),
        made('wood', 2.4, wood, .6),
        made('soft', 1., soft),
        made('gravel', .6, gravel),
        made('earth', 1.6, earth),
        made('tilled', 1.6, lambda s: (mix(.5, 1.5, smooth(.2, .8, s.layered(13, 1))), 0., .03*s.layered(13, 1))),
        made('stones', .6, stones),
        # Paint goes in flakes with clear edges.
        made('flakes', .9, lambda s: (1., .85*smooth(.51, .58, s.layered(13.2, 1)), none(s))),
    ]


def picture(sheets, px):
    def strip(values):
        shade, mask, *lean = (np.broadcast_to(v, (px, px)) for v in values)
        return np.hstack([shade/MOST_SHADE, mask, *(.5+v/MOST_LEAN/2 for v in lean)])
    grey = np.vstack([strip(values) for _, _, values in sheets])
    return Image.fromarray(np.rint(255*np.clip(grey, 0, 1)).astype(np.uint8), 'L').convert('RGB')


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    found = {'patterns': patterns(), 'grains': grains()}
    picture(found['patterns'], PATTERN_PX).save(OUT/'patterns.webp', lossless=True, method=6)
    picture(found['grains'], GRAIN_PX).save(OUT/'grains.webp', quality=88, method=6)
    sizes = {kind: {name: about for name, about, _ in sheets} for kind, sheets in found.items()}
    text = json.dumps({'mostShade': MOST_SHADE, 'mostLean': MOST_LEAN, **sizes}, indent=1)
    (OUT/'patterns.json').write_text(text+'\n', encoding='utf8', newline='\n')


if __name__ == '__main__':
    main()
