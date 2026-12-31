# SPDX-License-Identifier: AGPL-3.0-or-later
"""Measure grid sensitivity with translated and resized pairs of noisy flat faces."""
import argparse
import ctypes
import hashlib
import io
import json
import subprocess
from pathlib import Path

from offline_validation import np
from native_engine import ENGINE
from study import geometry


def walls(offset, width, angle, count, scatter, seed):
    """Ideal opposing patches measured in separate groups of frames."""
    c, s = np.cos(angle), np.sin(angle)
    normal = np.array([c, s, 0.])
    tangent = np.array([-s, c, 0.])
    vertical = np.array([0., 0., 1.])
    center = np.array([0., 0., 275.]) + offset * normal
    dots = np.array([[-26, -23, 300], [26, -23, 300], [-28, 25, 300],
                     [30, 23, 300], [-2, -2, 300]], '<f8')
    rng = np.random.default_rng(seed)
    poses, frames = [], []
    for sign in (-1, 1):
        for t in np.arange(count) * (2 * np.pi / count):
            eye = (center + sign * (270 + width * .5) * normal + 55 * np.cos(t) * tangent
                   - (28 + 25 * np.sin(t)) * vertical)
            rotation = np.stack([sign * vertical, tangent, -sign * normal], axis=1)
            poses.append(np.c_[rotation, eye])
            u, v = rng.uniform(-5., 5., (2, 620))
            d = sign * (width * .5) + rng.normal(0, scatter, len(u))
            points = center + u[:, None] * tangent + v[:, None] * vertical + d[:, None] * normal
            frames.append((points - eye) @ rotation)
    data = io.BytesIO()
    np.savez(data, poses=np.array(poses, dtype='<f4'), markers=dots, xyz=np.vstack(frames).astype('<f4'),
             lengths=np.array([len(x) for x in frames], '<i4'), errors=np.full(len(frames), .09, '<f8'))

    def evaluate(vertices):
        delta = vertices - center
        hits = delta[(abs(delta @ tangent) < 3.75) & (abs(delta @ vertical) < 3.75)] @ normal
        if min(np.sum(hits < 0), np.sum(hits > 0)) < 250:
            raise ValueError('Insufficient data on both faces')
        return [float(np.median(hits[hits * sign > 0]) - sign * width * .5) for sign in (-1, 1)]

    return data.getvalue(), evaluate


def run(engine, data, evaluate, options):
    cmd = [engine, 'study', '-', '--object', 'metal', '--cut', *options]
    flags = subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS
    r = subprocess.run(cmd, input=data, capture_output=True, timeout=45, creationflags=flags)
    header, _, payload = r.stdout.partition(b'\n')
    info = json.loads(header)
    if not info.get('ok') or r.returncode:
        raise RuntimeError(info.get('error', 'Missing mesh'))
    vertices, _ = geometry(payload, info['triangles'])
    return evaluate(vertices)


def sweep(engines):
    # Keep noise and poses matched within each sweep. Widths, offsets and
    # normals are used solely to generate and evaluate the recordings.
    for name, angle, count, noise, seed in [('fixed', 0., 95, .085, 3109),
                                           ('resize', 0., 95, .085, 6512),
                                           ('angled', .17, 95, .085, 7811),
                                           ('sparse', .03, 24, .125, 4403)]:
        for j in range(10):
            delta = .038 * j
            width = 13.44 + (delta if name == 'resize' else 0)
            offset = delta * .5 if name == 'resize' else delta
            case = walls(offset, width, angle, count, noise, seed)
            for method, (path, digest, options) in engines.items():
                errors = run(path, *case, options)
                yield dict(case=name, method=method, index=j, width_mm=width, offset_mm=offset,
                           angle_rad=angle, frames_per_side=count, noise_mm=noise, seed=seed,
                           face_error_mm=errors, width_error_mm=errors[1]-errors[0], engine_sha256=digest)


def build(path, options):
    path = path.resolve(strict=True)
    with path.open('rb') as f:
        return path, hashlib.file_digest(f, 'sha256').hexdigest(), options


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', type=Path, default=ENGINE)
    parser.add_argument('--previous', type=Path, help='Optional older build with the metal preset')
    args = parser.parse_args()
    ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)
    engines = {}
    if args.previous:
        engines['previous'] = build(args.previous, [])
    engines['fast'] = build(args.engine, ['--fast'])
    engines['fine'] = build(args.engine, ['--detail'])
    for row in sweep(engines):
        print(json.dumps(row), flush=True)
