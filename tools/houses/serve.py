# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds houses for the web page with the neighbouring repository roof_generator.

Reads one request per line from stdin and answers with lines of JSON: one for every lot
as soon as it stands, then one with ``done``. The outlines of all lots go ahead of them. docs/houses/architecture.md says who asks
for what; the shapes of the lots are written to ``--out`` in the form of ``mesh.py``.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from concurrent.futures.process import BrokenProcessPool
from dataclasses import replace
import hashlib
import json
import multiprocessing
import os
from pathlib import Path
import pickle
import sys
import threading
import traceback

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
MAKER = Path(os.environ.get('ROOF_GENERATOR') or HERE.parents[2]/'roof_generator')
sys.path[:0] = [str(HERE), str(MAKER/'python'), str(MAKER/'addon')]

import mesh

# The shape of a roof is not kept; no roof of a house rises higher than this over the place for a line.
ROOF_ABOVE_ENTRY = 3.
# No car gets down a road narrower than this.
CAR_ROAD = 2.4


def code_version():
    """Changes with every edit of the code that decides what a lot looks like."""
    files = sorted([*(MAKER/'python'/'street').rglob('*.py'), *(MAKER/'addon').rglob('*.py'), HERE/'serve.py', HERE/'mesh.py'])
    code = hashlib.sha256()
    for path in files:
        text = path.read_bytes()
        code.update(f'{path.name} {len(text)}\n'.encode()+text)
    return code.hexdigest()


def settled(value):
    """Plain data without the rounding errors that a lot picks up on its way there and back."""
    if isinstance(value, float):
        return round(value, 5)+0.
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


def service_of(house):
    """Where lines from a pole may arrive, what they must keep clear of, and their way from there to the meter."""
    from street.drops import _run
    if not getattr(house, 'attachments', None):
        return None
    flat = lambda points: [[round(q, 3) for q in p[:2]] for p in points]
    return {
        'entries': [{'point': [round(q, 3) for q in a.point], 'heading': round(a.heading, 4), 'arc': round(a.arc, 4),
                     'run': [[round(q, 3) for q in p] for p in _run(house, a.point)]} for a in house.attachments],
        'walls': flat(house.storeys[-1]), 'top': round(house.attachments[0].point[2]+ROOF_ABOVE_ENTRY, 3)}


def build_lot(out, name, args):
    from street.parts import Parts
    from street.town import _house
    built, why = _house(*args)
    whole, near = mesh.pack(built.parts, built.props, built.place.points)
    write(out/f'{name}.near', near)
    write(out/f'{name}.mesh', whole)
    return replace(built, parts=Parts(), props=[]), why


class Lots:
    """Runs what a town is made of; a lot that was built before is not built again."""
    def __init__(self, pool, out, version, tell):
        self.pool, self.out, self.version, self.tell = pool, out, version, tell
        self.built = {}

    def each(self, work, *columns):
        rows = list(zip(*columns))
        if work.__name__ != '_house':
            return self.divide(work, rows)
        rows = [on_its_road(args) for args in rows]
        self.tell({'sites': [{'lot': args[1].key, 'ring': ring_of(args[1])} for args in rows]})
        results, waiting = [None]*len(rows), {}
        for i, args in enumerate(rows):
            name = name_of(self.version, args)
            found = self.known(name)
            if found:
                results[i] = self.report(args, *found)
            else:
                waiting[self.pool.submit(build_lot, self.out, name, args)] = i, name
        for job in as_completed(waiting):
            i, name = waiting[job]
            results[i] = self.report(rows[i], name, *job.result())
            self.remember(rows[i], name, *job.result())
        return results

    def divide(self, work, rows):
        """What a block was divided into without a plan takes long to find, and is the same every time."""
        files = [self.out/f'{name_of(self.version, args)}.division' for args in rows]
        results = [None]*len(rows)
        waiting = {}
        for i, (args, file) in enumerate(zip(rows, files)):
            try:
                results[i] = pickle.loads(file.read_bytes())
            except (OSError, EOFError, pickle.UnpicklingError):
                waiting[i] = self.pool.submit(work, *args)
        for i, job in waiting.items():
            results[i] = job.result()
            if rows[i][-1] is None:
                write(files[i], pickle.dumps(results[i]))
        return results

    def known(self, name):
        if name not in self.built:
            try:
                self.built[name] = pickle.loads((self.out/f'{name}.lot').read_bytes())
            except (OSError, EOFError, pickle.UnpicklingError):
                return None
        return self.built[name] if (self.out/f'{self.built[name][0]}.mesh').exists() else None

    def remember(self, args, name, built, why):
        # The next request brings the plan made here and must find the same lot.
        district, lot, _plan, builder = args
        again = name_of(self.version, (district, lot, getattr(built, 'plan', None), builder))
        for key in {name, again}:
            self.built[key] = name, built, why
            write(self.out/f'{key}.lot', pickle.dumps(self.built[key]))

    def report(self, args, name, built, why):
        self.shown[args[1].key] = {'lot': args[1].key, 'mesh': name, 'ring': ring_of(args[1]), 'service': service_of(built)}
        self.tell(self.shown[args[1].key])
        return built, why


def forget_old(out, most=1 << 30):
    files = sorted(((p.stat().st_mtime, p.stat().st_size, p) for p in out.iterdir()), reverse=True)
    size = 0
    for _, bytes_, path in files:
        size += bytes_
        if size > most:
            path.unlink(missing_ok=True)


def answer(lots, request):
    from street.district import zones
    from street.town import build
    lots.shown = {}
    districts = zones({'like': request['district'], 'areas': request['areas']})
    town = build(request['roads'], request['seed'], districts, request.get('plan'), lots.each)
    return {'done': True, 'lots': list(lots.shown.values()), 'openings': town.openings, 'plan': town.plan, 'refused': town.refused}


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
        lots = Lots(pool, options.out, version, tell)
        for line in sys.stdin:
            if code_version() != version:
                return tell({'stale': True})
            try:
                tell(answer(lots, json.loads(line)))
            except Exception as error:
                traceback.print_exc()
                tell({'failed': f'{type(error).__name__}: {error}'})
                if isinstance(error, BrokenProcessPool):
                    return


if __name__ == '__main__':
    main()
