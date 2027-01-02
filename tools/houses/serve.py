# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds houses for the web page with the neighbouring repository roof_generator.

Reads one request per line from stdin and answers with lines of JSON: one for every lot
as soon as it stands, then one with ``done``. The outlines of the lots go ahead of them, told again as more are known. A line with
nothing but ``seen`` tells where the camera has gone meanwhile, and one with ``gone`` that nobody waits any more. docs/houses/architecture.md says who asks
for what; the shapes of the lots are written to ``--out`` in the form of ``mesh.py``, and what grows on them in that of ``plants.py``.
"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, as_completed, wait
from concurrent.futures.process import BrokenProcessPool
from dataclasses import dataclass, replace
import hashlib
import json
import math
import multiprocessing
import os
from pathlib import Path
import pickle
import queue
import sys
import threading
import time
import traceback
import uuid

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
MAKER = Path(os.environ.get('ROOF_GENERATOR') or HERE.parents[2]/'roof_generator')
sys.path[:0] = [str(HERE), str(MAKER/'python'), str(MAKER/'addon')]

import mesh
import plants

# The shape of a roof is not kept; no roof of a house rises higher than this over the place for a line.
ROOF_ABOVE_ENTRY = 3.
# Of the small poles that ``street.equipment.own_pole`` makes: the radius where a line is held, and
# where the pipe opens, along the front of the lot and above the ground. Steel is its own pipe, and
# is entered from the side.
OWN_POLES = {'concrete': (.061, (.095, 5.35)), 'steel': (.057, (.068, 5.35))}
# No car gets down a road narrower than this.
CAR_ROAD = 2.4
# What is this near counts as seen, and what is not seen as this many times as far off.
BESIDE = 15.
UNSEEN = 4.
# The page lays out its plain houses anew for every answer.
DIVIDED_EVERY = .4
# How far the shapes for a distance may be off, in metres.
COARSE = {'near': .04, 'mid': .1, 'far': .3, 'rough': 1.}
# The first that is seen of a town comes before all else, so it is not to carry what grows there.
BARE = {'rough'}


def code_version():
    """Changes with every edit of the code that decides what a lot looks like."""
    files = sorted([*(MAKER/'python'/'street').rglob('*.py'), *(MAKER/'addon').rglob('*.py'), HERE/'serve.py', HERE/'mesh.py', HERE/'plants.py'])
    code = hashlib.sha256()
    for path in files:
        text = path.read_bytes()
        code.update(f'{path.name} {len(text)}\n'.encode()+text)
    return code.hexdigest()


def settled(value):
    """Plain data without the rounding errors that a lot picks up on its way there and back."""
    if isinstance(value, float):
        near = round(value, 5)
        # JSON written by the page has no point in a whole number.
        return int(near) if near.is_integer() else near
    if isinstance(value, dict):
        return {str(k): settled(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [settled(v) for v in value]
    return [type(value).__name__, settled(vars(value))] if hasattr(value, '__dict__') else value


def name_of(version, args):
    return hashlib.sha256((version+json.dumps(settled(args), sort_keys=True)).encode()).hexdigest()[:32]


def write(path, data):
    """Another worker may be writing the same lot."""
    part = path.with_suffix(f'.{os.getpid()}.part')
    part.write_bytes(data)
    os.replace(part, path)


def on_its_road(args):
    from street.plan import place_of
    district, lot, *rest = args
    place = place_of(lot)
    return args if place.roads[place.front] >= CAR_ROAD else (replace(district, cars=0.), lot, *rest)


def ring_of(lot):
    """The outline of a lot from its front edge on."""
    from street.plan import place_of
    place = place_of(lot)
    return [[round(q, 3) for q in p[:2]] for p in place.points[place.front:]+place.points[:place.front]]


def front_of(lot):
    """The side of a road that the lot is entered from; None at the corner of two."""
    from street.plan import front_side
    name = front_side(lot).name
    return [name[1], name[2]] if name[0] == 'road' else None


def own_poles(out, version):
    """The files with the small poles, by what they are made of. Each stands at 0 along the x axis, its box towards y."""
    from street.equipment import own_pole
    from street.drops import OWN_POLE
    from street.parts import Parts
    ends = (-.13, 0.), (.13, 0.)
    files = {}
    for of in OWN_POLES:
        parts, name = Parts(), name_of(version, ['own pole', of])
        own_pole(parts, *ends, OWN_POLE, of)
        write(out/f'{name}.mesh', mesh.pack(parts, [], ends))
        files[of] = name
    return files


def stands_of(house, files):
    """Where the house could have a small pole of its own for a line that reaches none of its walls."""
    stands = getattr(house, 'stands', None)
    if not stands or not files:
        return None
    from street.drops import CONCRETE_UNTIL, OWN_POLE
    of = 'concrete' if house.year < CONCRETE_UNTIL else 'steel'
    radius, mouth = OWN_POLES[of]
    return {'mesh': files[of], 'high': OWN_POLE, 'radius': radius, 'mouth': mouth,
            'at': [[*(round((p+q)/2, 3) for p, q in zip(w.a, w.b)), round(math.atan2(w.u[1], w.u[0]), 4)] for w in stands]}


def service_of(house, files):
    """Where lines from a pole may arrive, what they must keep clear of, and their way from there to the meter."""
    from street.drops import _run
    if not getattr(house, 'attachments', None):
        return None
    flat = lambda points: [[round(q, 3) for q in p[:2]] for p in points]
    return {
        'entries': [{'point': [round(q, 3) for q in a.point], 'heading': round(a.heading, 4), 'arc': round(a.arc, 4),
                     'run': [[round(q, 3) for q in p] for p in _run(house, a.point)]} for a in house.attachments],
        'walls': flat(house.storeys[-1]), 'top': round(house.attachments[0].point[2]+ROOF_ABOVE_ENTRY, 3), 'stands': stands_of(house, files)}


def openings_of(house, lot, corners):
    """Those on the edge between two roads are told along the nearer one, as if it went on; that edge is not lowered.
    Last comes the year of the house, where it is known."""
    from street.plan import openings
    result = []
    year = getattr(house, 'year', None)
    for name, a, b, kind in openings(house, lot):
        if name[0] == 'road':
            result.append((*name[1:3], a, b, kind, *(() if year is None else (False, year))))
        elif name[0] == 'corner' and name[1:4] in corners:
            long, begins, ends = corners[name[1:4]]
            road, role, side = name[1:4] if a+b < long else name[4:7]
            near, far, mouth = (a, b, begins) if a+b < long else (long-b, long-a, ends)
            result.append((road, side, *((mouth+near, mouth+far) if role == 'end' else (mouth-far, mouth-near)), kind, True, *(() if year is None else (year,))))
    return result


def corners_of(roads):
    """How long the edge between two roads is, and where along them it begins and ends."""
    lines = {(e['segment'], e['side']): e['along'] for e in roads['edges']}

    def mouth(road, role, side):
        return lines[road, side][-1 if role == 'end' else 0]
    return {tuple(c['to']): (sum(math.dist(p[:2], q[:2]) for p, q in zip(c['points'], c['points'][1:])), mouth(*c['to']), mouth(*c['from']))
            for c in roads['corners'] if all((end[0], end[2]) in lines for end in (c['to'], c['from']))}


def far_from(seen):
    """How long a lot may wait, by its place and where the camera is."""
    if not seen:
        return lambda point: 0.
    (x, y), (east, north), edge = seen['at'], seen['toward'], math.cos(seen['wide'])

    def wait_of(point):
        dx, dy = point[0]-x, point[1]-y
        away = math.hypot(dx, dy)
        return away if away < BESIDE or dx*east+dy*north >= away*edge else away*UNSEEN
    return wait_of


def build_lot(out, name, args):
    from street.coarse import coarse
    from street.parts import Parts
    from street.town import _house
    built, why = _house(*args)
    about = built.props, built.place.points, plants.files(out, {prop[0] for prop in built.props})
    for level, off in COARSE.items():
        write(out/f'{name}.{level}', mesh.pack(coarse(built.parts, off), *(([], built.place.points, {}) if level in BARE else about), off=off))
    write(out/f'{name}.mesh', mesh.pack(built.parts, *about))
    return replace(built, parts=Parts(), props=[]), why


class Gone(Exception):
    """Nobody waits for the answer any more."""


class Lots:
    """Runs what a town is made of; a lot that was built before is not built again."""
    def __init__(self, pool, out, version, tell, ahead=8, poles=None):
        self.pool, self.out, self.version, self.tell, self.ahead = pool, out, version, tell, ahead
        self.poles = poles
        self.built = {}
        self.seen = None
        self.gone = False
        self.kept = []
        self.corners, self.at_corners, self.dated = {}, {}, {}
        self.last = None

    def each(self, work, *columns):
        rows = list(zip(*columns))
        if work.__name__ != '_house':
            return self.divide(work, rows)
        rows = [on_its_road(args) for args in rows]
        rings = [ring_of(args[1]) for args in rows]
        self.tell({'kept': self.kept, 'sites': self.sites_of([[args[1] for args in rows]]), 'whole': True})
        results, left, running = [None]*len(rows), [], {}

        def turns(seen):
            wait_of = far_from(seen)
            return lambda i: wait_of(rings[i][0])
        seen = self.seen
        for i in sorted(range(len(rows)), key=turns(seen)):
            name = name_of(self.version, rows[i])
            found = self.known(name)
            if found:
                results[i] = self.report(rows[i], *found)
            else:
                left.append((i, name))
        left.reverse()
        # What the pool has been given waits its turn there, wherever the camera goes.
        while left or running:
            self.stay()
            while left and len(running) < self.ahead:
                if self.seen is not seen:
                    seen = self.seen
                    turn = turns(seen)
                    left.sort(key=lambda lot: turn(lot[0]), reverse=True)
                i, name = left.pop()
                running[self.pool.submit(build_lot, self.out, name, rows[i])] = i, name
            done = wait(running, return_when=FIRST_COMPLETED).done
            for job in [job for job in running if job in done]:
                i, name = running.pop(job)
                results[i] = self.report(rows[i], name, *job.result())
                self.remember(rows[i], name, *job.result())
        return results

    def stay(self):
        if self.gone:
            raise Gone('the page went away')

    def tell_sites(self, divisions, older):
        """Of every block by its division, or by an older one while there is none."""
        blocks = [self.sites_of(new) if new else old for new, old in zip(divisions, older)]
        self.tell({'kept': self.kept, 'sites': [site for block in blocks if block for site in block]})

    def divide(self, work, rows):
        """What a block was divided into without a plan takes long to find, and is the same every time.
        Its lots are told of as they are found, those near the camera first."""
        files = [self.out/f'{name_of(self.version, args)}.division' for args in rows]
        # What older code made of the same blocks is near enough to be shown meanwhile.
        older = [self.out/f'{name_of("", args)}.sites' for args in rows]
        results = [None]*len(rows)
        shown = [None]*len(rows)
        waiting = {}
        wait_of = far_from(self.seen)
        for i in sorted(range(len(rows)), key=lambda i: wait_of(rows[i][1][0].a)):
            args, file = rows[i], files[i]
            try:
                results[i] = pickle.loads(file.read_bytes())
            except (OSError, EOFError, pickle.UnpicklingError):
                waiting[self.pool.submit(work, *args)] = i
                shown[i] = json.loads(older[i].read_bytes()) if older[i].exists() else None
        told = 0.
        if any(shown):
            self.tell_sites(results, shown)
        for job in as_completed(waiting):
            if self.gone:
                for other in waiting:
                    other.cancel()
                self.stay()
            i = waiting[job]
            results[i] = job.result()
            if rows[i][-1] is None:
                write(files[i], pickle.dumps(results[i]))
                write(older[i], json.dumps(self.sites_of(results[i])).encode())
            if time.monotonic()-told > DIVIDED_EVERY:
                told = time.monotonic()
                self.tell_sites(results, shown)
        return results

    @staticmethod
    def sites_of(division):
        return [{'lot': lot.key, 'ring': ring_of(lot), 'front': front_of(lot)} for lot in division[0]]

    def known(self, name):
        if name not in self.built:
            try:
                self.built[name] = pickle.loads((self.out/f'{name}.lot').read_bytes())
            except (OSError, EOFError, pickle.UnpicklingError):
                return None
        return self.built[name] if all((self.out/f'{self.built[name][0]}.{level}').exists() for level in (*COARSE, 'mesh')) else None

    def remember(self, args, name, built, why):
        # The next request brings the plan made here and must find the same lot.
        district, lot, _plan, builder = args
        again = name_of(self.version, (district, lot, getattr(built, 'plan', None), builder))
        for key in {name, again}:
            self.built[key] = name, built, why
            write(self.out/f'{key}.lot', pickle.dumps(self.built[key]))

    def report(self, args, name, built, why):
        self.shown[args[1].key] = {'lot': args[1].key, 'mesh': name, 'ring': ring_of(args[1]), 'service': service_of(built, self.poles)}
        openings = openings_of(built, args[1], self.corners)
        self.at_corners[args[1].key] = [opening for opening in openings if opening[5:6] == (True,)]
        self.dated.update((opening[:4], opening) for opening in openings if opening[5:6] == (False,))
        self.tell({**self.shown[args[1].key], 'openings': openings})
        return built, why


def forget_old(out, most=3 << 30):
    """The sample town alone takes 1.3 GiB, and is built anew beside what older code made of it."""
    lots = {}
    for path in out.iterdir():
        if path.suffix != '.plant':
            lots.setdefault(path.stem, []).append((path.stat().st_mtime, path.stat().st_size, path))
    size = 0
    for files in sorted(lots.values(), key=lambda files: max(at for at, _, _ in files), reverse=True):
        size += sum(bytes_ for _, bytes_, _ in files)
        if size > most:
            for _, _, path in files:
                path.unlink(missing_ok=True)


def rounds(roads):
    """The sides of roads round every block, walked as ``read_blocks`` does, with all it reads of them;
    None instead where the sides do not close."""
    from street.blocks import _straight
    segments = {s['id']: s for s in roads['segments']}
    roads_at = Counter(node for s in roads['segments'] for node in s['nodes'])
    lines = {(e['segment'], e['side']): e for e in roads['edges']}
    corners = {tuple(c['to']): c for c in roads['corners']}

    def shape(points, along=()):
        # Driveways put points on a straight edge that do not change the block.
        kept = _straight(points, along or range(len(points)), '', 0.)
        return [[*side.a, *(side.s if along else ())] for side in kept]+[p[:2] for p in points[-1:]]
    result, left = [], set(lines)
    for start in sorted(lines):
        here, sides, read = start, [], []
        while here in left:
            left.discard(here)
            sides.append(here)
            (number, side), line = here, lines[here]
            road, role = segments[number], 'end' if side == 'left' else 'start'
            read.append([number, side, road['width'], road['on_ground'], line.get('pavement'), shape(line['points'], line['along'])])
            corner = corners.get((number, role, side))
            if corner:
                read.append([corner['to'], corner['from'], shape(corner['points']), segments[corner['from'][0]]['width']])
                here = corner['from'][0], corner['from'][2]
            elif roads_at[road['nodes'][role == 'end']] == 1:
                here = number, 'right' if side == 'left' else 'left'
            else:
                here = None
        if sides:
            result.append((sides, json.dumps(read) if here == start else None))
    return result


@dataclass
class Block:
    openings: list
    refused: list


def answer(lots, request):
    """A block that is as it was for the answer that the page has is not asked for again."""
    from street.district import zones
    from street.town import build
    about = json.dumps([request['seed'], request['district'], request['areas']])
    last = lots.last if lots.last and lots.last['number'] == request.get('after') and lots.last['about'] == about else {'blocks': {}}
    walked = rounds(request['roads'])
    blocks = {read: last['blocks'][read] for _, read in walked if read in last['blocks']}
    changed = {side for sides, read in walked if read not in blocks for side in sides}
    roads = {**request['roads'], 'edges': [e for e in request['roads']['edges'] if (e['segment'], e['side']) in changed]}
    lots.corners, lots.at_corners, lots.dated = corners_of(roads), {}, {}
    lots.shown, lots.kept = {}, sorted(key for key, _ in blocks.values())
    town = build(roads, request['seed'], zones({'like': request['district'], 'areas': request['areas']}), request.get('plan'), lots.each)
    round_of = {side: at for at, (sides, _) in enumerate(walked) for side in sides}
    openings, refused = defaultdict(list), defaultdict(list)
    for opening in town.openings:
        openings[round_of[tuple(opening[:2])]].append(lots.dated.get(tuple(opening[:4]), opening))
    for why in town.refused:
        what, lot = why.split(' ', 2)[:2]
        refused[lot.rsplit('/', 1)[0] if what == 'lot' else None].append(why)
    for key in town.plan:
        # A block is named after one of its sides.
        name = key.rsplit('/', 1)[1]
        at = round_of[int(name[:-1]), {'l': 'left', 'r': 'right'}[name[-1]]]
        blocks[walked[at][1]] = key, Block(openings[at]+[o for lot, found in lots.at_corners.items() if lot.rsplit('/', 1)[0] == key for o in found], refused[key])
    lots.last = {'number': uuid.uuid4().hex, 'about': about, 'blocks': blocks}
    known = [block for _, block in sorted(blocks.values(), key=lambda named: named[0])]
    return {'done': True, 'number': lots.last['number'], 'kept': lots.kept, 'lots': list(lots.shown.values()), 'plan': town.plan,
            'openings': [o for block in known for o in block.openings], 'refused': refused[None]+[why for block in known for why in block.refused]}


def own_stdin():
    """Windows lets no worker start that shares the input while a thread waits for a line of it."""
    lines = os.fdopen(os.dup(sys.stdin.fileno()), encoding='utf-8')
    nothing = os.open(os.devnull, os.O_RDONLY)
    os.dup2(nothing, sys.stdin.fileno())
    os.close(nothing)
    return lines


def listen(lines, asked, lots):
    """The camera moves on while a request is being answered."""
    for line in lines:
        said = json.loads(line)
        if said.pop('gone', False):
            lots.gone = True
            continue
        lots.seen = said.pop('seen', None)
        if said:
            lots.gone = False
            asked.put(said)
    asked.put(None)


def end_with_parent():
    """A worker whose parent was killed would wait for work for ever."""
    parent = multiprocessing.parent_process()
    threading.Thread(target=lambda: (parent.join(), os._exit(0)), daemon=True).start()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 4)-2))
    options = parser.parse_args()
    lines = sys.stdout
    sys.stdout = sys.stderr

    def tell(line):
        lines.write(json.dumps(line)+'\n')
        lines.flush()

    if not (MAKER/'python'/'street'/'town.py').exists():
        return tell({'missing': str(MAKER)})
    options.out.mkdir(parents=True, exist_ok=True)
    forget_old(options.out)
    version = code_version()
    with ProcessPoolExecutor(options.jobs, initializer=end_with_parent) as pool:
        # Each worker finds the next lot at hand; more would be built where the camera no longer is.
        lots = Lots(pool, options.out, version, tell, options.jobs+2, own_poles(options.out, version))
        asked = queue.SimpleQueue()
        threading.Thread(target=listen, args=(own_stdin(), asked, lots), daemon=True).start()
        while (request := asked.get()) is not None:
            if code_version() != version:
                return tell({'stale': True})
            try:
                tell(answer(lots, request))
            except Gone as why:
                tell({'failed': str(why)})
            except Exception as error:
                traceback.print_exc()
                tell({'failed': f'{type(error).__name__}: {error}'})
                if isinstance(error, BrokenProcessPool):
                    return


if __name__ == '__main__':
    main()
