# SPDX-License-Identifier: AGPL-3.0-or-later
"""Paired local tests of the native surface settings. Never opens a camera or saves a mesh."""
import argparse
import ctypes
import io
import json
import subprocess
from pathlib import Path

from offline_validation import np, simulated
from native_engine import ENGINE
from compare_review import PRESETS
from study import geometry
from validate_recordings import mesh_trial, near_surface, split


METHODS = (('fast', ['--fast']), ('fine', ['--detail']),
           ('align', ['--detail', '--refine-frames']))


def recorded(engine, path, periods=(24, 72, 144), methods=METHODS):
    with np.load(path, allow_pickle=False) as scan:
        frames = np.split(scan['xyz'], np.cumsum(scan['lengths'])[:-1])
        data = (scan['markers'], np.arange(len(frames)), scan['poses'], scan['errors'], frames)
        index = int(scan['object'].item()) if 'object' in scan else -1
        preset = PRESETS[index] if 0 <= index < len(PRESETS) else 'general'
        camera = scan.get('rectified_camera')
        journal = None
        if 'marker_model' in scan and scan['marker_model'].item() == 1 and 'observations' in scan:
            obs = scan['observations']
            stamps = scan['frame_times'] if 'frame_times' in scan else np.unique(obs[:, 0])
            if len(stamps) == len(frames):
                journal = stamps, obs
    for period in periods:
        if period < 1 or period >= len(frames):
            raise ValueError('Select a period shorter than the recording')
        for fold in (0, 1):
            # All methods use identical frame blocks, sample positions and marker poses.
            train, ref = split(data, period, fold, True, journal=journal, camera=camera)
            for method, flags in methods:
                result = mesh_trial(engine, ['--object', preset, *flags], train, ref)
                if 'error' in result:
                    raise RuntimeError(result['error'])
                yield dict(source=path.name, object=preset, period=period, fold=fold,
                           method=method, **result)


def synthetic(engine, seeds):
    for kind in ('sphere', 'ring', 'step'):
        for material in ('matte', 'reflective', 'sparse'):
            for seed in seeds:
                stream = io.BytesIO()
                visible, distance = simulated(stream, kind, material, seed)
                rng = np.random.default_rng(seed+1560)
                ref = visible[rng.permutation(len(visible))[:16000]].astype('f4')
                for method, flags in METHODS:
                    r = subprocess.run([engine, 'study', '-', '--object', 'metal', *flags],
                                       input=stream.getvalue(), capture_output=True, timeout=120,
                                       creationflags=subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS)
                    header, _, payload = r.stdout.partition(b'\n')
                    info = json.loads(header)
                    if not info.get('ok') or r.returncode:
                        raise RuntimeError(info.get('error', 'Missing native mesh'))
                    vertices, faces = geometry(payload, info['triangles'])
                    tri = vertices[faces]
                    cross = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
                    area = .5*np.linalg.norm(cross, axis=1).astype('f8')
                    if not (area > 0).all() or info['nonmanifold_edges']:
                        raise ValueError('Invalid triangles')
                    # Sample exported surface by area so smaller triangles have no advantage.
                    rng = np.random.default_rng(911)
                    i = rng.choice(len(area), size=32000, p=area/area.sum())
                    a, b, c = tri[i].transpose(1, 0, 2)
                    u, w = rng.uniform(size=(2, len(a), 1))
                    u = np.sqrt(u)
                    d = distance((1-u)*a+u*((1-w)*b+w*c))
                    e = near_surface(ref, tri)
                    yield dict(kind=kind, material=material, seed=seed, method=method,
                               true_to_mesh_median_mm=float(np.median(e)),
                               true_to_mesh_p90_mm=float(np.percentile(e, 90)),
                               true_to_mesh_015=float(np.mean(e <= .15)),
                               mesh_to_true_median_mm=float(np.median(abs(d))),
                               mesh_to_true_p90_mm=float(np.percentile(abs(d), 90)),
                               mesh_to_true_015=float(np.mean(abs(d) <= .15)),
                               signed_median_mm=float(np.median(d)), area_mm2=float(area.sum()),
                               frames_adjusted=info['frame_fit']['frames'],
                               vertices_adjusted=info['detail_vertices'],
                               **{k: info[k] for k in ('triangles', 'boundary_edges', 'components',
                                                       'spacing_mm', 'nonmanifold_edges')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', type=Path, default=ENGINE)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--depth-comparison', action='store_true',
                       help='Compare the recorded depths and the new multi-view fit using the same fine mesh settings')
    modes.add_argument('--preset-only', action='store_true',
                        help='Test only the recorded object preset, including on older builds')
    parser.add_argument('--simulate', action='store_true', help='Add tests on surfaces with known shapes')
    parser.add_argument('--seed', type=int, action='append', help='Repeatable. Overrides the three test seeds.')
    parser.add_argument('scans', type=Path, nargs='*')
    args = parser.parse_args()
    if not args.scans and not args.simulate:
        parser.error('Supply an NPZ path or --simulate')
    if (args.preset_only or args.depth_comparison) and args.simulate:
        parser.error('Preset and depth comparisons require recorded scans')
    ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)
    engine = args.engine.resolve(strict=True)
    methods = (('preset', []),) if args.preset_only else METHODS
    if args.depth_comparison:
        methods = (('recorded', ['--detail', '--recorded-depth']), ('adaptive', ['--detail']))
    for path in args.scans:
        for row in recorded(engine, path, methods=methods):
            print(json.dumps(row), flush=True)
    if args.simulate:
        for row in synthetic(engine, args.seed or (1627, 8091, 3791)):
            print(json.dumps(row), flush=True)
