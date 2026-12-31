# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare a fixed-size sampling budget on matching local stereo packets."""
import argparse
import ctypes
import json
from pathlib import Path
from compare_views import read_views, replay, uniform, reference, np, DIRECT, near_surface
from native_engine import ENGINE


def compare(engine, path):
    stem = path.name.removesuffix('_stereo.bin')
    scan = json.loads(path.with_name(stem + '.json').read_text())
    record = dict(source=stem, metal=scan['metal'])
    if scan.get('profile', 'factory') != 'factory':
        return dict(**record, skip='Profile mismatch')
    marker_map, times, poses, errors, frames = read_views(path.with_name(stem + '_views.bin'), engine)
    c = marker_map.mean(0)
    n = np.linalg.svd(marker_map - c, full_matrices=False)[2][-1]
    if n @ c > 0:
        n = -n
    if np.std((marker_map-c) @ n) > .4:
        return dict(**record, skip='No reliable plate')
    # Locate identical frames using the original observations in the journal.
    lookup = {}
    for i, frame in enumerate(frames):
        key = frame.tobytes()
        lookup[key] = None if key in lookup else i
    original, _ = replay(engine, path, scan['metal'], True)
    old, _ = replay(engine, path, scan['metal'], budget='uniform')
    new, report = replay(engine, path, scan['metal'], budget='auto')
    ids, uniform_points, selected = [], [], []
    changed = samples = 0
    for (i, a, p), (j, b, x), (k, d, y) in zip(original, old, new, strict=True):
        if i != j or i != k or not np.array_equal(a,b) or not np.array_equal(b,d):
            raise ValueError('Tracker inputs changed during replay')
        if len(x) != len(y) or len(x) > 1550:
            raise ValueError('Frame budget changed')
        t = lookup.get(uniform(p).tobytes())
        if t is None or t in ids:
            continue
        ids.append(t)
        q = poses[t]
        changed += int(not np.array_equal(x,y))
        samples += len(x)
        for pts,out in [(x,uniform_points),(y,selected)]:
            world = pts @ q[:,:3].T + q[:,3]
            h = (world-c) @ n
            keep = (h>2) & (h<95) & (np.linalg.norm(world-c-h[:,None]*n,axis=1)<63)
            out.append(world[keep])
    if len(ids)<5:
        return dict(**record, skip='Too few matched frames')
    mask = np.min(abs(times[:,None]-times[ids]),axis=1)>.12
    if mask.sum()<30:
        return dict(**record, skip='Too few other views')
    tri = reference(engine, marker_map, poses, errors, frames, mask)
    for label, group in [('uniform',uniform_points),('adaptive',selected)]:
        points = np.concatenate(group).astype('f4')
        if len(points)<50:
            return dict(**record, skip='No part observations')
        dist = np.concatenate([near_surface(points[i:i+40000],tri) for i in range(0,len(points),40000)])
        good = dist<=.25
        cells = np.unique(np.floor(points[good]/.30).astype(int),axis=0)
        record[label] = dict(points=len(points),within_025=int(good.sum()),cells=len(cells),
                             fraction=float(good.mean()),median_mm=float(np.median(dist)))
    return dict(**record,matched=len(ids),budget=samples,changed=changed,prioritized=report['part_priority_frames'])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine',type=Path,default=ENGINE)
    parser.add_argument('paths',type=Path,nargs='*')
    args = parser.parse_args()
    ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1),0x4000)
    for file in (args.paths or sorted(DIRECT.glob('Laser_*_stereo.bin'))):
        print(json.dumps(compare(args.engine,file)),flush=True)
