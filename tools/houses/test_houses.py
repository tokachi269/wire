# SPDX-License-Identifier: GPL-3.0-or-later
"""python tools/houses/test_houses.py, without the house generator."""
from array import array
from concurrent.futures import Future
from dataclasses import dataclass
import json
import multiprocessing.connection
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mesh
import serve


def parts(*faces):
    """``faces``: material key, corners."""
    found = {}
    for key, corners in faces:
        points, rings = found.setdefault(key, ([], []))
        rings.append(tuple(range(len(points), len(points)+len(corners))))
        points.extend(corners)
    return SimpleNamespace(faces=found, water={})


def read(data):
    long, = struct.unpack_from('<I', data)
    head, at, groups = json.loads(data[4:4+long]), 4+long, {}
    for name, (count, indices) in head['groups'].items():
        made = {}
        for kind, code, each, items in (('points', 'h', 2, count*4), ('normals', 'b', 1, count*4), ('paint', 'B', 1, count*4),
                                        ('surfaces', 'B', 1, count*4), ('laid', 'h', 2, count*2), ('indices', 'I', 4, indices)):
            made[kind] = array(code, data[at:at+items*each])
            at += items*each
        groups[name] = made
    return head, groups, at


def wall(wide, high=2., x=100.):
    return [(x, 50., 0.), (x+wide, 50., 0.), (x+wide, 50., high), (x, 50., high)]


OUTLINE = [(95., 45.), (110., 45.), (110., 55.), (95., 55.)]


class Pack(unittest.TestCase):
    def packed(self, *faces, props=(), off=0.):
        return read(mesh.pack(parts(*faces), list(props), OUTLINE, off=off))[:2]

    def test_parts_faces_by_width_and_light(self):
        cases = [(('mortar', '#ffffff'), 1., 'big'), (('mortar', '#ffffff'), .4, 'big'), (('iron', '#111111'), .03, 'narrow'),
                 (('glass', 'clear'), 1., 'clear'), (('glass', 'dark'), 1., 'big'), (('car', '#223344'), .045, 'big')]
        for key, width, name in cases:
            with self.subTest(key=key, width=width):
                _, groups = self.packed((key, wall(width)))
                self.assertEqual({k: len(g['indices']) for k, g in groups.items() if g['indices']}, {name: 6})

    def test_keeps_everything_that_is_coarse(self):
        bar, pane = (('iron', '#111111'), wall(.006)), (('glass', 'clear'), wall(1.))
        net = ('net', '#111111'), wall(1.)
        for off, expected in ((0., 'narrow'), (.3, 'clear')):
            self.assertEqual({name for name, g in self.packed(net, off=off)[1].items() if g['indices']}, {expected})
        for off, expected in ((0., {'narrow': 6, 'clear': 6}), (.3, {'big': 6, 'clear': 6})):
            with self.subTest(off=off):
                _, groups = self.packed(bar, pane, off=off)
                self.assertEqual({name: len(g['indices']) for name, g in groups.items() if g['indices']}, expected)

    def test_draws_screens_whole_over_the_glass_behind(self):
        """What is seen through writes no depth, so that the order alone tells which is in front."""
        head, groups = self.packed(*((key, wall(1., x=x)) for key in (('screen',), ('glass', 'clear')) for x in (100., 104.)))
        clear = groups['clear']
        drawn = [(head['kinds'][clear['surfaces'][4*i]], clear['points'][4*i] > 0) for i in clear['indices'][::3]]
        self.assertEqual([kind.split(' ')[0] for kind, _ in drawn], ['glass']*4+['screen']*4)
        self.assertEqual([right for _, right in drawn[::2]], [right for _, right in drawn[1::2]], 'both halves of a face together')

    def test_draws_a_thing_whole_or_not_at_all(self):
        """The narrow sides of a board go with it, and a loose bar beside it does not."""
        def box(x, y, z, a, b, c):
            low = [(x, y, z), (x+a, y, z), (x+a, y+b, z), (x, y+b, z)]
            high = [(px, py, z+c) for px, py, _ in low]
            return [low[::-1], high, *([p, q, s, r] for p, q, r, s in zip(low, low[1:]+low[:1], high, high[1:]+high[:1]))]
        key = ('paint', '#445566')
        _, groups = self.packed(*[(key, face) for face in (*box(100., 50., 0., 1., .02, 1.), *box(102., 50., 0., .02, .02, 1.))])
        self.assertEqual({name: len(g['indices']) for name, g in groups.items() if g['indices']}, {'big': 36, 'narrow': 36})
        self.assertEqual(len(set(groups['big']['surfaces'][3::4])), 1)
        self.assertGreater(groups['big']['surfaces'][3], groups['narrow']['surfaces'][3])

    def test_lays_a_pattern_along_the_longest_edge(self):
        turn = lambda p, q: (100.+.8*p-.6*q, 50.+.6*p+.8*q, .1)
        floor = [turn(0., 0.), turn(0., 1.), turn(3., 1.), turn(3., 0.)][::-1]
        for key, expected in ((('tiles', '#888888'), {(0, 0), (3000, 0), (0, 1000), (3000, 1000)}), (('mortar', '#888888'), {(mesh.UNLAID,)*2})):
            with self.subTest(key):
                _, groups = self.packed((key, floor))
                places = groups['big']['laid']
                self.assertEqual(set(zip(places[::2], places[1::2])), expected)

    def test_tells_how_far_a_sheet_is_from_its_lower_edge(self):
        for key, expected in ((('tin', '#667788'), {0, 150}), (('mortar', '#667788'), {255})):
            with self.subTest(key):
                _, groups = self.packed((key, [(x, y, z+.4) for x, y, z in wall(2., 1.5)]))
                self.assertEqual(set(groups['big']['surfaces'][2::4]), expected)

    def test_leaves_out_what_cannot_be_seen(self):
        _, groups = self.packed((('iron', '#111111'), wall(.004, .05)))
        self.assertFalse(any(g['indices'] for g in groups.values()))

    def test_draws_a_roof_of_pieces_as_one_face_from_afar(self):
        slope = [(100., 50., 3.), (104., 50., 3.), (104., 52., 4.), (100., 52., 4.)]
        piece = [(100., 50., 3.02), (100.5, 50., 3.02), (100.5, 50.4, 3.22), (100., 50.4, 3.22)]
        upright = wall(1.)
        for pieces, pattern in (('kawara', 'tile'), ('slabs', 'slate')):
            with self.subTest(pieces):
                head, groups = self.packed((mesh.BELOW, slope), ((pieces, '#805040', .5), piece), (mesh.BELOW, upright))
                kinds = {name: {head['kinds'][k] for k in g['surfaces'][::4]} for name, g in groups.items()}
                self.assertEqual(kinds, {'big': {pattern, 'paint'}, 'clear': set(), 'narrow': {pieces, 'paint'}})
                self.assertEqual({name: len(g['indices']) for name, g in groups.items()}, {'big': 12, 'clear': 0, 'narrow': 12})
                self.assertLess(min(groups['big']['points'][2::4])*head['scale'], 3.)
        # What lies along the edges of a slope has no other face in its place.
        head, groups = self.packed((mesh.BELOW, slope), (('kawara', '#805040', .5, 'edge'), piece), (('kawara', '#805040', .5), piece))
        kinds = {name: {head['kinds'][k] for k in g['surfaces'][::4]} for name, g in groups.items()}
        self.assertEqual(kinds, {'big': {'tile', 'kawara edge'}, 'clear': set(), 'narrow': {'kawara', 'paint'}})
        _, groups = self.packed((('kawara', '#805040', .5), piece))
        self.assertEqual(len(groups['big']['indices']), 6)

    def test_keeps_a_small_cut_piece_as_long_as_the_slope_below(self):
        slope = [(100., 50., 3.), (104., 50., 3.), (104., 52., 4.), (100., 52., 4.)]
        cut = [(103., 50., 3.02), (103.03, 50., 3.02), (103.03, 50.03, 3.035)]
        for pieces in ('kawara', 'slabs'):
            with self.subTest(pieces):
                _, groups = self.packed((mesh.BELOW, slope), ((pieces, '#805040', .5), cut))
                self.assertEqual(len(set(groups['narrow']['surfaces'][3::4])), 1)

    def test_keeps_place_colour_and_dirt(self):
        head, groups = self.packed((('siding', 'tile', '#102030', .5), wall(3.)), props=[('ball', 1.00004, 2., .12, 1., 0.)])
        points = groups['big']['points']
        at = {tuple(round(head['origin'][k]*(k < 2)+points[i+k]*head['scale'], 3) if k < 2 else round(points[i+2]*head['scale'], 3)
                    for k in range(3)) for i in range(0, len(points), 4)}
        self.assertEqual(at, set(wall(3.)))
        self.assertEqual(list(groups['big']['paint'][:4]), [16, 32, 48, 128])
        self.assertEqual(head['kinds'], ['siding tile'])
        self.assertEqual(head['props'], [['ball', 1., 2., .12, 1., 0.]])

    def test_turns_a_car_that_looks_inwards(self):
        x, y, z = (100., 104.), (50., 52.), (0., 1.5)
        sides = [[(x[0], y[0], q), (x[1], y[0], q), (x[1], y[1], q), (x[0], y[1], q)][::1 if q else -1] for q in z]
        sides += [[(a[0], a[1], z[0]), (b[0], b[1], z[0]), (b[0], b[1], z[1]), (a[0], a[1], z[1])]
                  for a, b in zip(sides[1], sides[1][1:]+sides[1][:1])]
        keys = [('rubber', '#111111'), *[('car', '#223344')]*4, ('car glass', '')]
        for name, turn in (('outwards', 1), ('inwards', -1)):
            with self.subTest(name):
                away = [(key, [(px+20., py, pz) for px, py, pz in face]) for key, face in ((('rubber', '#111111'), sides[0][::-1]),)]
                made = parts(*[(key, face[::turn]) for key, face in zip(keys, sides)], *away)
                inward = {(key, i) for key, faces in mesh.inside_out(made).items() for i in faces}
                self.assertEqual(len(inward), 6 if turn < 0 else 0)
                self.assertNotIn((('rubber', '#111111'), 1), inward)

    def test_ends_where_the_head_says(self):
        data = mesh.pack(parts((('mortar', ''), wall(1.)), (('iron', ''), wall(.02))), [], OUTLINE)
        self.assertEqual(read(data)[2], len(data))
        self.assertEqual((4+struct.unpack_from('<I', data)[0]) % 4, 0)

    def test_fills_an_outline_that_turns_inwards(self):
        ring = [(100., 50., 0.), (104., 50., 0.), (104., 54., 0.), (102., 54., 0.), (102., 52., 0.), (100., 52., 0.)]
        cut = mesh.ears(ring, (0., 0., 1.))
        area = sum(abs((ring[b][0]-ring[a][0])*(ring[c][1]-ring[a][1])-(ring[b][1]-ring[a][1])*(ring[c][0]-ring[a][0]))/2 for a, b, c in cut)
        self.assertEqual(len(cut), 4)
        self.assertAlmostEqual(area, 12.)


@dataclass(frozen=True)
class District:
    cars: float = .85


# Every edge of a lot lies on the same road.
RING = [SimpleNamespace(name=('road', 7, 'left'))]*3


class Now:
    """A pool that does its work at once and keeps count."""
    def __init__(self):
        self.built = []

    def submit(self, work, *given):
        if work is not serve.build_lot:
            done = Future()
            done.set_result(work(*given))
            return done
        out, name, args = given
        self.built.append(args[1].key)
        self.cars = {**getattr(self, 'cars', {}), args[1].key: args[0].cars}
        for level in (*serve.COARSE, 'mesh'):
            (out/f'{name}.{level}').write_bytes(b'')
        built = SimpleNamespace(place=SimpleNamespace(points=[(0., 0.), (4., 0.), (4., 9.)], front=0), plan={'storeys': 2},
                                storeys=(((0., 0.), (4., 0.), (4., 9.)),), attachments=[SimpleNamespace(point=(2., 0., 5.65), heading=0., arc=3.)])
        done = Future()
        done.set_result((built, ''))
        return done


def _house():
    raise AssertionError('a lot is built by build_lot')


class Lots(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        plan = SimpleNamespace(place_of=lambda lot: SimpleNamespace(points=[(0., 0.), (4., 0.), (0., 9.)], front=1, roads={1: getattr(lot, 'road', 4.)}),
                               front_side=lambda lot: next(side for side in lot.ring if side.name[0] == 'road'),
                               openings=lambda house, lot: [(('road', 7, 'left'), 1., 2.5, 'car'), (('cut',), 0., 1., 'people')])
        drops = SimpleNamespace(_run=lambda house, start: [])
        modules = patch.dict(sys.modules, {'street': SimpleNamespace(plan=plan, drops=drops), 'street.plan': plan, 'street.drops': drops})
        modules.start()
        self.addCleanup(modules.stop)
        self.out, self.pool, self.told = Path(self.folder.name), Now(), []

    def lots(self, version='1'):
        lots = serve.Lots(self.pool, self.out, version, self.told.append)
        lots.shown = {}
        return lots

    def ask(self, lots, *asked):
        self.pool.built.clear()
        rows = [(District(), SimpleNamespace(key=key, width=width, ring=RING), plan, 'builder') for key, width, plan in asked]
        lots.each(_house, *zip(*rows))
        return self.pool.built[:]

    def test_tells_ways_in_beside_a_junction_along_the_nearer_road(self):
        roads = {'edges': [{'segment': n, 'side': 'left', 'along': [3., 20.]} for n in (1, 2)],
                 'corners': [{'to': [1, 'end', 'left'], 'from': [2, 'start', 'left'], 'points': [[0., 0., 0.], [6., 0., 0.]]}]}
        name = 'corner', 1, 'end', 'left', 2, 'start', 'left'
        found = [(name, .5, 1.5, 'car'), (name, 3.5, 5., 'people')]
        with patch.object(sys.modules['street.plan'], 'openings', lambda house, lot: found):
            self.assertEqual(serve.openings_of(None, None, serve.corners_of(roads)),
                             [(1, 'left', 20.5, 21.5, 'car', True), (2, 'left', .5, 2., 'people', True)])

    def test_tells_the_year_of_the_house_last(self):
        found = [(('road', 7, 'left'), 1., 2.5, 'car'), (('corner', 1, 'end', 'left', 2, 'start', 'left'), .5, 1.5, 'car')]
        corners = {(1, 'end', 'left'): (6., 20., 3.)}
        with patch.object(sys.modules['street.plan'], 'openings', lambda house, lot: found):
            self.assertEqual(serve.openings_of(SimpleNamespace(year=1987), None, corners),
                             [(7, 'left', 1., 2.5, 'car', False, 1987), (1, 'left', 20.5, 21.5, 'car', True, 1987)])

    def test_builds_a_lot_once(self):
        lots = self.lots()
        self.assertEqual(self.ask(lots, ('a/0', 9., None), ('a/1', 9., None)), ['a/0', 'a/1'])
        self.assertEqual(self.told[0], {'kept': [], 'sites': [{'lot': key, 'ring': [[4., 0.], [0., 9.], [0., 0.]], 'front': [7, 'left']} for key in ('a/0', 'a/1')], 'whole': True})
        self.assertEqual(self.told[1]['ring'], [[4., 0.], [0., 9.], [0., 0.]])
        self.assertEqual(self.told[1]['openings'], [(7, 'left', 1., 2.5, 'car')])
        self.assertEqual(self.told[1]['service'], {'entries': [{'point': [2., 0., 5.65], 'heading': 0., 'arc': 3., 'run': []}],
                                                   'walls': [[0., 0.], [4., 0.], [4., 9.]], 'top': 8.65, 'stands': None})
        plan = {'storeys': 2}
        cases = [('asked again', [('a/0', 9., None), ('a/1', 9., None)], []),
                 ('with the plan it was given', [('a/0', 9., plan), ('a/1', 9., plan)], []),
                 ('rounding', [('a/0', 9.+1e-12, plan)], []),
                 ('a whole number without its point', [('a/0', 9, {'storeys': 2.})], []),
                 ('another width', [('a/0', 9.1, plan), ('a/1', 9., plan)], ['a/0']),
                 ('another plan', [('a/1', 9., {'storeys': 3})], ['a/1'])]
        for name, asked, built in cases:
            with self.subTest(name):
                self.told.clear()
                self.assertEqual(self.ask(lots, *asked), built)
                self.assertEqual(len(self.told), 1+len(asked))

    def test_names_the_road_of_a_front_that_takes_several_sides_together(self):
        # The front of the place is then not the side of that number.
        cut, bent, corner = (SimpleNamespace(name=name) for name in (('cut', 'a', 'b'), ('road', 3, 'right', 0), ('corner', 5)))
        self.assertEqual(serve.front_of(SimpleNamespace(ring=[bent, cut, bent])), [3, 'right'])
        with patch.object(sys.modules['street.plan'], 'front_side', lambda lot: corner):
            self.assertIsNone(serve.front_of(SimpleNamespace(ring=[corner, cut])))

    def test_tells_where_a_small_pole_could_stand(self):
        wall = SimpleNamespace(a=(1., 2.), b=(1., 2.26), u=(0., 1.))
        files = {'concrete': 'old', 'steel': 'new'}
        limits = {'street.drops': SimpleNamespace(CONCRETE_UNTIL=1990, OWN_POLE=5.55)}
        with patch.dict(sys.modules, limits):
            for year, name in ((1989, 'old'), (1990, 'new')):
                told = serve.stands_of(SimpleNamespace(stands=[wall], year=year), files)
                self.assertEqual((told['mesh'], told['high'], told['at']), (name, 5.55, [[1., 2.13, 1.5708]]))
            self.assertIsNone(serve.stands_of(SimpleNamespace(stands=[], year=1989), files))
            self.assertIsNone(serve.stands_of(SimpleNamespace(year=1989), files))

    def test_builds_first_what_the_camera_sees_and_what_is_near(self):
        def built(lots):
            self.pool.built.clear()
            rows = [(District(), SimpleNamespace(key=key, at=at, ring=RING), None, 'builder')
                    for key, at in (('far', (90., 0.)), ('behind', (-40., 0.)), ('ahead', (60., 5.)), ('beside', (0., -8.)))]
            lots.each(_house, *zip(*rows))
            return self.pool.built[:]
        plan = sys.modules['street.plan']
        with patch.object(plan, 'place_of', lambda lot: SimpleNamespace(points=[(*lot.at, 0.)]*3, front=0, roads={0: 4.})):
            self.assertEqual(built(self.lots()), ['far', 'behind', 'ahead', 'beside'])
            lots = self.lots('2')
            lots.seen = {'at': [0., 0.], 'toward': [1., 0.], 'wide': .6}
            self.assertEqual(built(lots), ['beside', 'ahead', 'far', 'behind'])
            self.assertEqual([told['lot'] for told in self.told if 'lot' in told][-4:], ['beside', 'ahead', 'far', 'behind'])
            # The camera turns round once two lots are on their way.
            lots = self.lots('3')
            lots.ahead = 1
            lots.seen = {'at': [0., 0.], 'toward': [1., 0.], 'wide': .6}
            submit = self.pool.submit

            def turning(work, *given):
                if len(self.pool.built) == 1:
                    lots.seen = {'at': [0., 0.], 'toward': [-1., 0.], 'wide': .6}
                return submit(work, *given)
            with patch.object(self.pool, 'submit', turning):
                self.assertEqual(built(lots), ['beside', 'ahead', 'behind', 'far'])

    def test_leaves_no_car_where_none_gets_to(self):
        lots = [SimpleNamespace(key=f'a/{road}', road=road, ring=RING) for road in (1.8, 2.7, 4.)]
        self.lots().each(_house, *zip(*[(District(), lot, None, 'builder') for lot in lots]))
        self.assertEqual(self.pool.cars, {'a/1.8': 0., 'a/2.7': .85, 'a/4.0': .85})

    def test_divides_a_block_once(self):
        divided = []

        def _divide(district, ring, key, plan):
            divided.append(key)
            return [SimpleNamespace(key=f'{key}/{district}', ring=RING)], {'key': key}, plan is not None
        rings = [[SimpleNamespace(a=(x, 0.))] for x in (100., 0.)]

        def ask(lots, *plans, seen=None):
            divided.clear()
            lots.seen = seen
            return lots.each(_divide, ['suburb', 'inner'], rings, ['a', 'b'], plans), divided[:]
        first = [([SimpleNamespace(key='a/suburb', ring=RING)], {'key': 'a'}, False), ([SimpleNamespace(key='b/inner', ring=RING)], {'key': 'b'}, False)]
        self.assertEqual(ask(self.lots(), None, None), (first, ['a', 'b']))
        self.assertEqual(ask(self.lots(), None, None), (first, []))
        self.assertEqual(ask(self.lots('2'), None, None), (first, ['a', 'b']))
        # A plan is followed again, which is quick and hardly ever the same twice.
        self.assertEqual(ask(self.lots(), {'key': 'a'}, None)[1], ['a'])
        self.assertEqual(ask(self.lots(), {'key': 'a'}, None)[1], ['a'])
        # The page can show a block that is divided before all of them are.
        self.told.clear()
        near = {'at': [0., 0.], 'toward': [1., 0.], 'wide': 1.}
        self.assertEqual(ask(self.lots('3'), None, None, seen=near), (first, ['b', 'a']))
        self.assertEqual([site['lot'] for site in self.told[0]['sites']], ['a/suburb', 'b/inner'], 'as older code divided them')
        self.told.clear()
        lots = self.lots('4')
        for path in self.out.glob('*.sites'):
            path.unlink()
        ask(lots, None, None, seen=near)
        # Of what is ready at the same moment any may be the first.
        self.assertEqual(len(self.told[0]['sites']), 1)

    def test_gives_up_when_nobody_waits(self):
        lots = self.lots()
        lots.gone = True
        with self.assertRaises(serve.Gone):
            self.ask(lots, ('a/0', 9., None))
        self.assertEqual(self.pool.built, [])

    def test_writes_each_shape_from_the_parts_as_built(self):
        bar, asked = parts((('iron', '#111111'), wall(.006))), []
        house = SimpleNamespace(parts=bar, props=[], place=SimpleNamespace(points=OUTLINE))
        modules = {'street.coarse': SimpleNamespace(coarse=lambda of, off: asked.append((of is bar, off)) or of),
                   'street.parts': SimpleNamespace(Parts=parts), 'street.town': SimpleNamespace(_house=lambda: (house, ''))}
        with patch.dict(sys.modules, modules), patch.object(serve, 'replace', lambda built, **_: built), \
                patch.object(serve, 'plants', SimpleNamespace(files=lambda *_: {})):
            serve.build_lot(self.out, 'a', ())
        self.assertEqual(asked, [(True, off) for off in serve.COARSE.values()])
        found = {p.suffix: {name for name, g in read(p.read_bytes())[1].items() if g['indices']} for p in self.out.iterdir()}
        self.assertEqual(found, {'.mesh': {'narrow'}, '.near': {'big'}, '.mid': {'big'}, '.far': {'big'}, '.rough': {'big'}})

    def test_outlives_the_process_but_not_the_code_or_the_file(self):
        self.ask(self.lots(), ('a/0', 9., None))
        self.assertEqual(self.ask(self.lots(), ('a/0', 9., None)), [])
        self.assertEqual(self.ask(self.lots('2'), ('a/0', 9., None)), ['a/0'])
        for path in self.out.glob('*.mesh'):
            path.unlink()
        self.assertEqual(self.ask(self.lots(), ('a/0', 9., None)), ['a/0'])

    def roads(self, *shift):
        # Two blocks side by side, road 3 between them: 1 and 2 go round the left one, 4 and 5 the right one.
        self.at = {n: [[n*10., 0., .1], [n*10.+5., 0., .1]] for n in range(1, 6)}
        for n, by, axis in shift:
            self.at[n][0][axis] += by
        corners = [((1, 'left'), (2, 'left')), ((2, 'left'), (3, 'left')), ((3, 'left'), (1, 'left')),
                   ((3, 'right'), (4, 'left')), ((4, 'left'), (5, 'left')), ((5, 'left'), (3, 'right'))]
        end = lambda side, leaves: 'end' if (side == 'left') == leaves else 'start'
        return {'version': 1, 'segments': [{'id': n, 'nodes': [n, n+1], 'width': 4., 'on_ground': True} for n in self.at],
                'edges': [{'segment': n, 'side': side, 'points': points, 'along': [0., 5.]} for n, points in self.at.items() for side in ('left', 'right')],
                'corners': [{'to': [a[0], end(a[1], True), a[1]], 'from': [b[0], end(b[1], False), b[1]], 'points': []} for a, b in corners]}

    def test_asks_only_for_the_blocks_that_changed(self):
        given = []

        def build(roads, seed, zones, plan, each):
            sides = {(edge['segment'], edge['side']) for edge in roads['edges']}
            keys = [key for key, side in ((f'{seed}/1l', (1, 'left')), (f'{seed}/3r', (3, 'right'))) if side in sides]
            given.append(keys)
            lots = [SimpleNamespace(key=f'{key}/0', ring=RING) for key in keys]
            each(_house, [District()]*len(keys), lots, [None]*len(keys), ['b']*len(keys))
            openings = [(int(key[2]), 'left' if key[3] == 'l' else 'right', len(given), 9.) for key in keys]
            return SimpleNamespace(openings=openings, plan={key: {'made': len(given)} for key in keys},
                                   refused=[f'lot {key}/0 stays open: round {len(given)}' for key in keys]+['road 2 is odd'])
        lots, after = self.lots(), None

        def ask(roads, **more):
            nonlocal after
            self.told.clear()
            said = serve.answer(lots, {'roads': roads, 'seed': 1, 'district': 'suburb', 'areas': [], 'after': after, **more})
            after = said['number']
            self.assertEqual(self.told[0]['kept'], said['kept'])
            self.assertEqual([lot['lot'] for lot in said['lots']], [f'{key}/0' for key in given[-1]])
            self.assertEqual(sorted(said['plan']), given[-1])
            return given[-1], said
        def straight(points, along, name, width):
            if not points:
                return []
            keep = [0, *(i for i in range(1, len(points)-1) if points[i][1] != points[0][1]), len(points)-1]
            return [SimpleNamespace(a=tuple(points[i][:2]), s=(along[i], along[j])) for i, j in zip(keep, keep[1:])]
        town, district = SimpleNamespace(build=build), SimpleNamespace(zones=lambda data: data)
        with patch.dict(sys.modules, {'street.town': town, 'street.district': district, 'street.blocks': SimpleNamespace(_straight=straight)}):
            self.assertEqual(ask(self.roads())[0], ['1/1l', '1/3r'])
            built, said = ask(self.roads())
            self.assertEqual((built, said['kept']), ([], ['1/1l', '1/3r']))
            self.assertEqual(ask(self.roads((5, .7, 2)))[0], [], 'higher only')
            lowered = self.roads()
            for edge in lowered['edges']:
                (x, y, z), *rest = edge['points']
                edge['points'], edge['along'] = [[x, y, z], [x+2., y, z-.05], *rest], [0., 2., 5.]
            self.assertEqual(ask(lowered)[0], [], 'a point where a driveway begins')
            built, said = ask(self.roads((5, .7, 0)))
            self.assertEqual((built, said['kept']), (['1/3r'], ['1/1l']))
            self.assertEqual(said['openings'], [(1, 'left', 1, 9.), (3, 'right', 5, 9.)])
            self.assertEqual(said['refused'], ['road 2 is odd', 'lot 1/1l/0 stays open: round 1', 'lot 1/3r/0 stays open: round 5'])
            self.assertEqual(ask(self.roads((3, .7, 0)))[0], ['1/1l', '1/3r'], 'the road between them')
            for name, more in (('another district', {'district': 'inner'}), ('a page that knows nothing', {'after': None}),
                               ('the answer to another page', {'after': 'x'}), ('another seed', {'seed': 2})):
                with self.subTest(name):
                    self.assertEqual(len(ask(self.roads((3, .7, 0)), **more)[0]), 2)
                    ask(self.roads((3, .7, 0)))
            broken = self.roads((3, .7, 0))
            del broken['corners'][0]
            self.assertEqual(ask(broken)[0], ['1/1l'], 'an outline that no longer closes')

    @unittest.skipUnless(os.name == 'nt', 'waits for a process by its handle')
    def test_workers_end_with_a_parent_that_is_killed(self):
        import _winapi
        parent = subprocess.Popen([sys.executable, '-B', '-c', f'''
import os, sys, time
sys.path.insert(0, {str(Path(serve.__file__).parent)!r})
from concurrent.futures import ProcessPoolExecutor
import serve
pool = ProcessPoolExecutor(1, initializer=serve.end_with_parent)
print(pool.submit(os.getpid).result(), flush=True)
time.sleep(60)
'''], stdout=subprocess.PIPE, text=True)
        with parent:
            may_wait, may_stop = 0x00100000, 0x0001
            worker = _winapi.OpenProcess(may_wait | may_stop, False, int(parent.stdout.readline()))
            self.addCleanup(_winapi.CloseHandle, worker)
            parent.kill()
        ended = multiprocessing.connection.wait([worker], 10)
        if not ended:
            _winapi.TerminateProcess(worker, 1)
        self.assertTrue(ended)

    def test_starts_workers_while_it_waits_for_the_next_line(self):
        parent = subprocess.Popen([sys.executable, '-B', '-c', f'''
import os, queue, sys, threading, types
sys.path.insert(0, {str(Path(serve.__file__).parent)!r})
from concurrent.futures import ProcessPoolExecutor
import serve
lots, asked = types.SimpleNamespace(seen=None), queue.SimpleQueue()
threading.Thread(target=serve.listen, args=(serve.own_stdin(), asked, lots), daemon=True).start()
print(asked.get(), flush=True)
with ProcessPoolExecutor(1) as pool:
    print(pool.submit(abs, -3).result(), flush=True)
    print(asked.get(), lots.seen, flush=True)
'''], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.addCleanup(parent.kill)
        said = []

        def talk():
            with parent:
                parent.stdin.write('{"a": 1}\n')
                parent.stdin.flush()
                said.extend(parent.stdout.readline().strip() for _ in range(2))
                parent.stdin.write('{"seen": {"at": [1, 2]}}\n')
                parent.stdin.close()
                said.append(parent.stdout.readline().strip())
        talking = threading.Thread(target=talk, daemon=True)
        talking.start()
        talking.join(20)
        self.assertEqual(said, ["{'a': 1}", '3', "None {'at': [1, 2]}"])

    def test_forgets_the_oldest_files_first(self):
        import os
        for age, name in enumerate(('new', 'old', 'oldest')):
            (self.out/name).write_bytes(b'x'*10)
            os.utime(self.out/name, (1000-age, 1000-age))
        serve.forget_old(self.out, 20)
        self.assertEqual({p.name for p in self.out.iterdir()}, {'new', 'old'})

    def test_forgets_all_shapes_of_a_lot_or_none(self):
        import os
        for age, name in enumerate(('new.mesh', 'new.far', 'old.mesh', 'old.far')):
            (self.out/name).write_bytes(b'x'*10)
            os.utime(self.out/name, (1000-age, 1000-age))
        serve.forget_old(self.out, 30)
        self.assertEqual({p.name for p in self.out.iterdir()}, {'new.mesh', 'new.far'})

    def test_builds_a_lot_again_that_lacks_a_shape(self):
        for level in serve.COARSE:
            with self.subTest(level):
                self.ask(self.lots(), ('a/0', 9., None))
                self.assertEqual(self.ask(self.lots(), ('a/0', 9., None)), [])
                for path in self.out.glob(f'*.{level}'):
                    path.unlink()
                self.assertEqual(self.ask(self.lots(), ('a/0', 9., None)), ['a/0'])


if __name__ == '__main__':
    unittest.main()
