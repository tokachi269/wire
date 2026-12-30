# SPDX-License-Identifier: GPL-3.0-or-later
"""The plants of the generator for the web page, a file for every shape of a kind.

``web/src/render/plants.ts`` reads it: a header of JSON, then the leaves in the order of their use."""
import hashlib
import json
import os
from pathlib import Path
import struct

import numpy as np

# Of all lengths of leaves.
UNIT = .0002


def file_name(name):
    """Changes with the code that grows the plant."""
    from street import plants
    code = Path(plants.__file__).read_bytes()+Path(__file__).read_bytes()
    return hashlib.sha256(code+name.encode()).hexdigest()[:32]


def pack(name):
    from street.plants import BLADES, plant
    grown = plant(name)
    blades = sorted({leaves.blade for leaves in grown.leaves})
    rows, tones, order = [], [], []
    for leaves in grown.leaves:
        count = len(leaves.at)
        towards = leaves.out/np.maximum(np.linalg.norm(leaves.out, axis=1), 1e-9)[:, None]
        rows.append(np.concatenate((np.stack((leaves.at, leaves.along, leaves.across), 1).reshape(count, 9)/UNIT,
                                    np.full((count, 1), blades.index(leaves.blade))), 1))
        tones.append(np.concatenate((127*towards, 255*leaves.color), 1))
        order.append((np.arange(count)+.5)/count)
    # Every blade loses its leaves at the same pace.
    first = np.argsort(np.concatenate(order), kind='stable')
    rows, tones = (np.rint(np.concatenate(each)[first]) for each in (rows, tones))
    rows = np.clip(rows, -32767, 32767).astype('<i2')
    head = json.dumps({'height': grown.height, 'leaves': len(rows), 'unit': UNIT, 'blades': [BLADES[b] for b in blades],
                       'stems': grown.stems, 'fruits': grown.fruits}).encode()
    head += b' '*(-len(head) % 4)
    return b''.join((struct.pack('<I', len(head)), head, rows.tobytes(), tones[:, :3].astype('i1').tobytes(), tones[:, 3:].astype('u1').tobytes()))


def files(out, names):
    """The file of every plant by its name, written where it is missing."""
    try:
        import street.plants
    except ImportError:
        return {}
    found = {name: file_name(name) for name in sorted(names)}
    for name, file in found.items():
        path = out/f'{file}.plant'
        if not path.exists():
            # Another worker may be writing the same plant.
            part = path.with_suffix(f'.{os.getpid()}.part')
            part.write_bytes(pack(name))
            os.replace(part, path)
    return found
