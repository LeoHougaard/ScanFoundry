# SPDX-License-Identifier: AGPL-3.0-or-later
"""Replay the native stereo reconstruction in RAM. No device or desktop access.

Simulated input is triangulated from two independently perturbed emitter
images. --block uses fixed evaluation masks for one local reference recording.
The C++ engine never sees the ideal coordinates, masks or reference heights.
"""
import argparse
import ctypes
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "2"
import numpy as np
from laser import LINES, Q
from study import geometry

from native_engine import HERE, ENGINE
_fixtures = HERE / "fixtures.local.json"
BLOCK = json.loads(_fixtures.read_text(encoding="utf-8-sig")).get("block_sha256") if _fixtures.exists() else None
FX = float(Q[2, 3])
CX, CY = -Q[:2, 3]
BASE = 1.0 / float(Q[3, 2])
OFFSET = BASE * float(Q[3, 3])
COLUMNS = np.dtype([("id", "<u4"), ("cam", "3<f4"), ("world", "3<f4"), ("weight", "<f4")])


def groove_coordinates(x, y):
    """Radius and curved shoulder of an off-center annular groove, in mm."""
    return np.hypot(x-1.7, y+1.2), 9 + .045*y - .06*x + .002*(x*x+y*y)


def height(x, y, kind):
    if kind == "mixed":
        # A sloping, smooth patch blends into ridges of different widths
        # on the same sheet. No surface label is included in the archive.
        r = np.clip((x+1.5)/3, 0, 1)
        ripple = .083*np.cos(2*np.pi*y/2.42) + .036*np.cos(2*np.pi*x/1.31)
        bead = .14*np.exp(-((x-6-.86*np.sin(y*.45))/.30)**2)
        return 9+.03*x-.037*y + (3*r*r-2*r*r*r)*(ripple+bead)
    if kind == "ripple":
        return 9 + .095*np.cos(2*np.pi*x/2.4) + .045*np.cos(2*np.pi*y/1.2)
    if kind == "steps":
        return 9 + .20*(x > 0) + .54*(y > 5) + .085*(y < -5)
    if kind == "arc":
        return 8 + np.sqrt(np.maximum(0, 8.5**2 - x*x))
    if kind == "bead":
        return 9 + .14*np.exp(-(x/.30)**2) + .07*np.sin(2*np.pi*y/3)
    if kind == "groove":
        r, shoulder = groove_coordinates(x, y)
        return shoulder - .24*np.exp(-.5*((r-6.25)/.34)**2)
    if kind == "freeform":
        # The oblique ridge changes width and sign across a curved saddle.
        u, v = .8*x + .6*y, .8*y - .6*x
        ridge = np.exp(-.5*((u - 1.7*np.sin(.45*v))/(.55 + .19*np.cos(.55*v)))**2)
        return 9 + .007*u*v + .55*np.sin(.4*u-.15*v)*np.cos(.52*v) + .18*ridge*np.tanh(v)
    if kind == "face":
        return np.full_like(x, 9.)
    raise ValueError(kind)


def sheet(line, y, z):
    # Solve the intersection of the calibrated emitter and a stereo row.
    a, b, c, d, e, f = LINES[line, (y*5//1024).astype(int)].T
    m = d + b*y - 1
    h = f + (c*y + e)*y - 1.3 - OFFSET + FX*BASE/z
    return 2*h / (np.sqrt(m*m - 4*a*h) - m)


def pack(data):
    buf = io.BytesIO()
    np.savez(buf, **data)
    return buf.getvalue()


def simulate(kind="ripple", seed=1891, n=550, noise=.18, jitter=.018, fixed=False):
    rng = np.random.default_rng(seed)
    points, ideal, poses = [], [], []
    y = np.arange(344, 656, dtype=float)
    kernel = np.exp(-.5*(np.arange(-9, 10)/2.5)**2)
    kernel /= np.linalg.norm(kernel)

    def speckle():
        return noise * np.convolve(rng.normal(size=len(y)), kernel, "same")

    for i in range(n):
        line = int(rng.integers(3, 8))
        az = 4*np.pi*i/n + .07
        tilt = .43 + np.sin(az*2.5)*.26
        if fixed:
            az, tilt = .1, .3
        z0 = 285. if fixed else rng.uniform(240., 344.)
        if fixed:
            line = 5
        forward = np.array([np.cos(az)*np.sin(tilt), np.sin(az)*np.sin(tilt), -np.cos(tilt)])
        right = np.array([-np.sin(az), np.cos(az), 0])
        rot = np.column_stack([right, np.cross(forward, right), forward])
        mid = sheet(line, np.array([500.]), z0)[0]
        center = np.array([(mid-CX)*z0/FX, (500.-CY)*z0/FX, z0])
        origin = np.array([0., 0., 10.]) if fixed else np.r_[rng.uniform(-14., 14., 2), 10]
        shift = origin - rot @ center
        z = np.full_like(y, z0)
        for _ in range(10):
            left = sheet(line, y, z)
            xyz = np.c_[(left-CX)*z/FX, (y-CY)*z/FX, z]
            world = xyz @ rot.T + shift
            xw, yw, zw = world.T
            gap = zw - height(xw, yw, kind)
            z = z - gap/forward[2]
        valid = (abs(gap) < .001) & (abs(xw) < (6.6 if kind == "arc" else 12.5)) & (abs(yw) < 12.5)
        if valid.sum() < 4:
            continue
        right_px = left + OFFSET - FX*BASE/xyz[:, 2]
        left = left + speckle()
        right_px = right_px + speckle()
        measured = FX*BASE/(left-right_px+OFFSET)
        measured_xyz = np.c_[(left-CX)*measured/FX, (y-CY)*measured/FX, measured]
        points.append(measured_xyz[valid])
        ideal.append(world[valid])
        poses.append(np.c_[rot, shift + rng.normal(0, jitter, 3)])
    data = dict(xyz=np.vstack(points).astype("<f4"), poses=np.array(poses, "<f4"),
                lengths=np.array(list(map(len, points)), "<i4"),
                errors=np.full(len(poses), .07, "<f8"),
                markers=np.array([[-32,-29,0], [34,22,0], [-32,34,0], [29,-27,0], [1,26,0]], "<f8"))
    return data, np.vstack(ideal)


def sample_surface(vertices, faces, kind, pitch=.05, half=None):
    """Intersect a fixed lattice of vertical probes with the actual triangles.

    Measure the first surface seen from above. Keep missing probes missing.
    Use the same XY positions across runs, even when vertices or topology
    change. Offset by half a step to avoid probing the step discontinuity.
    """
    if half is None:
        half = np.array([6. if kind == "arc" else 11.8, 11.8])
    dims = np.rint(2*half/pitch).astype(int)
    origin = -half + pitch*.5
    depth = np.full(dims.prod(), -np.inf)
    for start in range(0, len(faces), 2500):
        sites = vertices[faces[start:start+2500]].astype(float)
        xy = (sites[:, :, :2] - origin)/pitch
        lo = np.ceil(xy.min(1)).astype(int).clip(0, dims)
        hi = (np.floor(xy.max(1)).astype(int)+1).clip(0, dims)
        size = np.maximum(hi-lo, 0)
        area = size[:, 0]*size[:, 1]
        which = np.repeat(np.arange(len(area)), area)
        local = np.arange(len(which)) - np.repeat(np.cumsum(area)-area, area)
        ix = lo[which, 0] + local % size[which, 0]
        iy = lo[which, 1] + local // size[which, 0]
        a, b, c = xy.transpose(1, 0, 2)
        u, v = b-a, c-a
        det = u[:, 0]*v[:, 1]-u[:, 1]*v[:, 0]
        dx, dy = ix-a[which, 0], iy-a[which, 1]
        good = abs(det[which]) > 1.e-10
        divisor = np.where(good, det[which], 1.)
        s = (dx*v[which, 1]-dy*v[which, 0])/divisor
        t = (dy*u[which, 0]-dx*u[which, 1])/divisor
        good &= (s >= -1.e-8) & (t >= -1.e-8) & (s+t <= 1+1.e-8)
        za, zb, zc = sites[which, :, 2].T
        z = za + s*(zb-za) + t*(zc-za)
        np.maximum.at(depth, (ix*dims[1]+iy)[good], z[good])
    ids = np.flatnonzero(np.isfinite(depth))
    xy = np.column_stack(np.unravel_index(ids, dims))*pitch + origin
    return np.column_stack((xy, depth[ids])), len(ids)/len(depth)


def study(engine, command, source, flags=(), *, surface=None):
    binary = isinstance(source, bytes)
    proc = subprocess.run([engine, command, "-" if binary else source, *flags],
                          input=source if binary else None, capture_output=True, timeout=360,
                          creationflags=subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    first, _, buf = proc.stdout.partition(b"\n")
    if not first:
        raise RuntimeError(f"{command} failed ({proc.returncode})")
    meta = json.loads(first)
    if not meta.get("ok") or proc.returncode:
        raise RuntimeError(meta)
    if command == "study":
        points, faces = geometry(buf, meta["triangles"])
        if surface == "triangles":
            meta["connectivity"] = hashlib.sha256(faces.tobytes()).digest()
            return points[faces], meta
        if callable(surface):
            return block_grid(points, faces, surface), meta
        if surface is not None:
            measured, meta["probe_coverage"] = sample_surface(points, faces, surface)
            return measured, meta
        return points[np.unique(faces)], meta
    if command == "study-depth":
        points = np.frombuffer(buf, dtype=COLUMNS)
        count = meta["rows"]
    elif command == "study-points":
        points = np.frombuffer(buf, dtype="<f4").reshape(-1, 3)
        count = meta["points"]
    else:
        raise ValueError(command)
    if len(points) != count:
        raise ValueError("Truncated native data")
    return points, meta


def error_stats(err):
    percentile = np.percentile(abs(err), [50, 90, 95, 99])
    return dict(n=len(err), median_mm=float(percentile[0]), p90_mm=float(percentile[1]),
                p95_mm=float(percentile[2]), p99_mm=float(percentile[3]),
                within_01=float(np.mean(abs(err) <= .1)))


def truth_stats(p, kind):
    x, y, z = p.T
    mask = (abs(x) < (6. if kind == "arc" else 11.8)) & (abs(y) < 11.8)
    err = np.hypot(x, z-8)-8.5 if kind == "arc" else z-height(x, y, kind)
    result = error_stats(err[mask])
    if kind == "ripple":
        basis = np.c_[np.ones(len(z)), np.cos(2*np.pi*x/2.4), np.cos(2*np.pi*y/1.2)]
        result["amplitude_mm"] = np.linalg.lstsq(basis[mask], z[mask], rcond=None)[0][1:].tolist()
    if kind == "steps":
        central = (abs(y) < 4) & (abs(x) > .45) & (abs(x) < 1.1)
        result["step_mm"] = float(np.median(z[central & (x > 0)]) - np.median(z[central & (x < 0)]))
        result["edge_median_mm"] = float(np.median(abs(err[(abs(x) < .24) & (abs(y) < 4)])))
    if kind == "bead":
        top = (abs(x) < .09) & (abs(y) < 10)
        result["crest_mm"] = float(np.mean(z[top] - .07*np.sin(y[top]*2*np.pi/3) - 9))
    if kind == "groove":
        # Use only the reconstructed geometry in each band. Keep the
        # depth and radius separate so a smooth, erased groove fails.
        r, shoulder = groove_coordinates(x, y)
        depth = shoulder - z
        band = np.abs(r-6.25)
        floor = depth[band < .08]
        if len(floor):
            result["groove_depth_mm"] = float(np.median(floor))
        shell = (band < .9) & (r > 0)
        # Compensate for the circumference of successive radial bins.
        weight = np.maximum(0., depth[shell]-.035) / r[shell]
        if weight.sum() > 0:
            result["groove_radius_mm"] = float(np.average(r[shell], weights=weight))
    return result


def synthetic(engine, kind, seed, frames=550):
    data, truth = simulate(kind, seed, n=frames)
    raw = pack(data)
    record = dict(test="simulated", shape=kind, seed=seed, frames=frames)
    for label, opt in [("recorded", ["--recorded-depth"]), ("adaptive", [])]:
        hits, meta = study(engine, "study-depth", raw, ["--keep-plate", *opt])
        idx = hits["id"]
        if label == "recorded":
            before = idx
        elif not np.array_equal(before, idx):
            raise ValueError("The comparison changed the selected measurements")
        mesh, info = study(engine, "study", raw, ["--object", "metal", "--full-scene", *opt], surface=kind)
        record[label] = dict(surface=truth_stats(hits["world"], kind),
                             space=error_stats(np.linalg.norm(hits["world"]-truth[idx], axis=1)),
                             mesh=truth_stats(mesh, kind), triangles=info["triangles"], coverage=info["probe_coverage"],
                             depth_fit=meta["depth_fit"], mesh_fit=info["depth_fit"])
    return record

MIXED_SCANS = ((11564, 1950, .230, .125), (12623, 2870, .170, .250),
               (13682, 1780, .135, .215), (14741, 2530, .250, .150))


def surface_study(engine, cases=MIXED_SCANS):
    """Compare local and fixed apertures on identical measured inputs."""
    modes = ("broad", "middle", "narrow", "adaptive")
    trials = []
    for seed, frames, left, right in cases:
        # Identical ideal stripes, poses and noise draws. Swap which
        # surface has weaker returns between trials.
        data, ideal = simulate("mixed", seed=seed, n=frames, noise=left)
        alt, other = simulate("mixed", seed=seed, n=frames, noise=right)
        if not np.array_equal(ideal, other):
            raise ValueError("Mismatched simulated stripes")
        mask = ideal[:, 0] > 0
        data["xyz"][mask] = alt["xyz"][mask]
        raw = pack(data)
        trial = dict(seed=seed, frames=frames, noise_px=[left, right], rms_mm={})
        xy = None
        for mode in modes:
            flags = ["--object", "general", "--full-scene", "--pitch", ".12"]
            if mode != "adaptive":
                flags.extend(["--fixed-fit", mode])
            points, info = study(engine, "study", raw, flags, surface="mixed")
            if not info["depth_fit"].get("local_fit_vertices"):
                raise ValueError("Mixed-surface study requires supported multi-view measurements")
            if xy is None:
                xy = points[:, :2]
                trial["coverage"] = info["probe_coverage"]
            elif not np.array_equal(xy, points[:, :2]):
                raise ValueError("Fixed and adaptive models cover different probe sites")
            x, y, z = points.T
            squared = (z-height(x, y, "mixed"))**2
            # Exclude the transition and outer crop in every method.
            smooth = (x < -2) & (abs(y) < 11)
            ridges = (x > 2) & (abs(y) < 11)
            if not smooth.any() or not ridges.any():
                raise ValueError("Both test regions need coverage")
            trial["rms_mm"][mode] = {
                name: float(np.sqrt(np.mean(squared[region])))
                for name, region in (("smooth", smooth), ("relief", ridges), ("both", smooth | ridges))
            }
        trials.append(trial)
    pooled = {mode: {key: float(np.sqrt(np.mean([row["rms_mm"][mode][key]**2 for row in trials])))
                     for key in ("smooth", "relief", "both")} for mode in modes}
    best = min(modes[:-1], key=lambda mode: pooled[mode]["both"])
    return dict(trials=trials, rms_mm=pooled, best_fixed=best, grid_mm=.12,
                interpretation="RMS height error against synthetic truth. Each trial has equal weight. "
                               "The fixed controls change the fit width only. This is not a physical accuracy test.")


def block_coordinates(path):
    # These are hand-selected regions on ONE archived block. Refuse other
    # archives even if they share a filename. This routine never runs in-app.
    if hashlib.sha256(path.read_bytes()).hexdigest().upper() != BLOCK:
        raise ValueError("Interior masks only apply to the original local reference recording")
    with np.load(path, allow_pickle=False) as data:
        marks = data["markers"]
    center = marks.mean(axis=0)
    normal = np.linalg.svd(marks-center, full_matrices=False)[2][-1]
    if normal @ center > 0:
        normal = -normal
    x = np.cross([0, 1, 0], normal)
    x /= np.linalg.norm(x)
    basis = np.column_stack([x, np.cross(normal, x), normal])
    angle = np.deg2rad(-2.75)
    c, s = np.cos(angle), np.sin(angle)
    rot = basis @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return lambda p: (p - center) @ rot - [8.23, -2.26, 24.57]


def interiors(q):
    half = [12.45, 37.36, 24.99]

    def nearest_bore(x, axis):
        if axis == 0:
            return abs(x)
        n, pitch = (2, 13.96) if axis == 1 else (1, 14.98)
        return abs(x - pitch*np.round(x/pitch).clip(-n, n))

    regions = {}
    for j, name in enumerate(("broad", "end", "top")):
        a, b = (j+1) % 3, (j+2) % 3
        for sign in ([-1, 1] if j < 2 else [1]):
            ids = np.flatnonzero((abs(q[:, a]) < half[a]-2) & (abs(q[:, b]) < half[b]-2) &
                                 (abs(q[:, j] - sign*half[j]) < 1.05))
            distance2 = nearest_bore(q[ids, a], a)**2 + nearest_bore(q[ids, b], b)**2
            regions[name + ("+" if sign == 1 else "-")] = ids[distance2 > 6.95**2], (a, b, j)
    return regions


def face_stats(p):
    # Measure roughness around a freely fitted plane, independently per
    # result. A rigid offset is intentionally not counted as roughness.
    xy, z = p[:, :2], p[:, 2]
    model = np.c_[xy, np.ones(len(z))]
    coef = np.array([0, 0, np.median(z)])
    for i in range(7):
        r = (z - model @ coef)/max(.12, .4*.6**i)
        w = 1/(1 + r*r)**1.3
        coef = np.linalg.solve(model.T @ (w[:, None]*model), model.T @ (w*z))
    residual = (z - model @ coef)/np.linalg.norm(np.r_[coef[:2], 1.])
    stats = error_stats(residual)
    cells = np.rint(xy).astype(int)
    bins = cells[:, 0]*1024 + cells[:, 1]
    stats.update(center_mm=float(coef[-1]), cells_1mm=len(np.unique(bins)),
                 good_cells_1mm=len(np.unique(bins[abs(residual) <= .1])))
    return stats


def block(engine, path, spacing=.5):
    project = block_coordinates(path)
    for label, cmd, flags in [("returns", "study-depth", ["--part"]),
                              ("spaced", "study-points", ["--part", "--distance", str(spacing)]),
                              ("mesh", "study", ["--main"])]:
        result = dict(test=label, source=path.name, flags=flags)
        for key, extra in [("recorded", ["--recorded-depth"]), ("adaptive", [])]:
            values, meta = study(engine, cmd, path, flags + extra)
            if label == "returns":
                q = project(values["world"])
                if key == "recorded":
                    regions = interiors(q)
                    ids = values["id"].copy()
                elif not np.array_equal(ids, values["id"]):
                    raise ValueError("The comparison changed the selected measurements")
            else:
                q = project(values)
                regions = interiors(q)
            stats = {name: face_stats(q[index][:, axes]) for name, (index, axes) in regions.items()}
            result[key] = dict(count=len(q), faces=stats, depth_fit=meta["depth_fit"])
            if label == "mesh":
                result[key].update(triangles=meta["triangles"], boundary_edges=meta["boundary_edges"],
                                   nonmanifold_edges=meta["nonmanifold_edges"])
            del values, q
        yield result


def block_grid(vertices, triangles, project):
    # Pairs of meshes are intersected at the same physical XY, XZ or YZ
    # coordinates. This is a distance between two independently reconstructed
    # surfaces. It uses no fitted plane, nominal dimensions or rescaling.
    q = project(vertices)
    half = [12.45, 37.36, 24.99]
    out = {}
    for j, name in enumerate(("broad", "end", "top")):
        a, b = (j+1) % 3, (j+2) % 3
        for sign in ([-1, 1] if j < 2 else [1]):
            k = name + ("+" if sign == 1 else "-")
            oriented = q[:, [a, b, j]] * [1., 1., sign]
            face = abs(oriented[:, 2] - half[j]) < 1.05
            faces = triangles[face[triangles].all(axis=1)]
            points, _ = sample_surface(oriented, faces, None, pitch=.2,
                                       half=np.array([half[a], half[b]]).round(1)+.2)
            world = points[:, np.argsort([a, b, j])]
            world[:, j] *= sign
            ids = interiors(world)[k][0]
            # Lattice positions, stored sparsely. The same order and
            # origin are used for all four meshes.
            cell = np.rint(points[ids, :2]*10).astype(np.int64)
            out[k] = (cell[:, 0]*2048+cell[:, 1], points[ids, 2])
    return out


def recordings(path, period):
    with np.load(path, allow_pickle=False) as scan:
        markers, pose, lengths = scan["markers"], scan["poses"], scan["lengths"]
        obs = scan.get("observations")
        times = scan.get("frame_times")
        if times is None and obs is not None:
            times = np.unique(obs[:, 0])
        # Recovery can leave extra entries for views that did not track.
        # If their exact times are unavailable, retain the recorded poses
        # and skip this journal entirely. Never infer a correspondence.
        if not 0 < period < len(lengths):
            raise ValueError("Choose a split smaller than the frame count")
        ids = np.arange(len(lengths)) // period % 2
        xyz = scan["xyz"]
        for fold in (0, 1):
            keep = ids == fold
            kwargs = {key: scan[key] for key in ("object", "marker_model", "rectified_camera") if key in scan}
            if "errors" in scan:
                kwargs["errors"] = scan["errors"][keep]
            if obs is not None and times is not None and len(times) == len(pose):
                kwargs["frame_times"] = times[keep]
                kwargs["observations"] = obs[np.isin(obs[:, 0], times[keep])]
            yield pack(dict(xyz=xyz[np.repeat(keep, lengths)], markers=markers, lengths=lengths[keep],
                            poses=pose[keep], **kwargs))


def repeatability(engine, path, period):
    project = block_coordinates(path)
    columns = {"recorded": [], "adaptive": []}
    for stream in recordings(path, period):
        for key, flags in [("recorded", ["--recorded-depth"]), ("adaptive", [])]:
            grid, _ = study(engine, "study", stream, ["--object", "metal", "--main", *flags],
                            surface=project)
            columns[key].append(grid)
    return dict(test="split_mesh", period=period, source=path.name, **compare_grids(columns))


def compare_grids(columns):
    stats = {}
    differences = {key: [] for key in columns}
    for key in columns:
        stats[key] = {}
    for name in columns["recorded"][0]:
        ids = [grid[name][0] for pair in columns.values() for grid in pair]
        common = ids[0]
        for x in ids[1:]:
            common = np.intersect1d(common, x)
        for key, pair in columns.items():
            (i, a), (j, b) = [grid[name] for grid in pair]
            old = a[np.intersect1d(i, common, return_indices=True)[1]]
            new = b[np.intersect1d(j, common, return_indices=True)[1]]
            stats[key][name] = dict(overlap=len(np.intersect1d(i, j)), n=len(common))
            if len(common):
                difference = new-old
                stats[key][name].update(error_stats(difference), signed_median_mm=float(np.median(difference)))
                differences[key].append(difference)
    if all(differences.values()):
        stats["pooled"] = {k: error_stats(np.concatenate(v)) for k, v in differences.items()}
    return stats


def separate_turns(engine, paths, legacy=False):
    """Compare complete recordings, held to ONE rigid alignment in both tests.

    The part moved on its plate. Get transforms from the raw alignment step
    once. Neither mesh can be realigned to score better. Old, fixed 6 mm
    discs need the same pivot correction here as in the combined scan.
    """
    from itertools import combinations
    sources = [p.resolve(strict=True) for p in paths]
    if len(set(sources)) != len(sources) or len(sources) < 2:
        raise ValueError("Supply separate block turns, with the base turn first")
    tags = [hashlib.sha256(p.read_bytes()).hexdigest().upper() for p in sources]
    if len(set(tags)) != len(tags) or BLOCK not in tags:
        raise ValueError("Use different recordings and include the local reference block")
    reference = tags.index(BLOCK)
    local = block_coordinates(sources[reference])
    settings = ["--object", "metal", "--main"]
    old = []
    for path in sources:
        with np.load(path, allow_pickle=False) as data:
            old.append(int(data["marker_model"].item()) == 0 if "marker_model" in data else True)
    if legacy and not any(old):
        raise ValueError("No legacy turns")
    extras = [value for p in sources[1:] for value in ("--add", p)]
    if legacy:
        extras.append("--legacy-6mm")
    proc = subprocess.run([engine, "mesh", sources[0], *settings, "--align-upright", *extras,
                           "--recorded-depth", "--dry-run"], capture_output=True, timeout=360,
                          creationflags=subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    report = json.loads(proc.stdout)
    if proc.returncode or not report.get("ok"):
        raise RuntimeError(report)
    poses = [np.eye(3, 4), *map(np.asarray, report["pass_to_base"])]
    if len(poses) != len(sources) or any(not x["applied"] for x in report["surface_alignment"]):
        raise ValueError("Unconfirmed part alignment")
    yield dict(test="fixed_alignment", sources=[p.name for p in sources], sha256=tags, legacy=legacy,
               pass_to_base=report["pass_to_base"], checks=report["surface_alignment"])
    ref = poses[reference]
    columns = {"recorded": [], "adaptive": []}
    for i, (path, pose) in enumerate(zip(sources, poses)):
        rotation = pose[:, :3].T @ ref[:, :3]
        shift = (pose[:, 3] - ref[:, 3]) @ ref[:, :3]
        if not (np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) and np.linalg.det(rotation) > 0):
            raise ValueError("Expected rigid registration")

        def project(p):
            return local(p @ rotation + shift)

        pivot = ["--legacy-6mm"] if legacy and old[i] else []
        for key, flags in [("recorded", ["--recorded-depth"]), ("adaptive", [])]:
            grid, _ = study(engine, "study", path, [*settings, *pivot, *flags], surface=project)
            columns[key].append(grid)
    for i, j in combinations(range(len(paths)), 2):
        pair = {key: [runs[i], runs[j]] for key, runs in columns.items()}
        yield dict(test="separate_turns", sources=[sources[i].name, sources[j].name], **compare_grids(pair))


def paired_surfaces(engine, path, period, methods=None):
    """Compare independent meshes in the saved marker coordinates, with no ICP."""
    from validate_recordings import near_surface
    if methods is None:
        methods = (("recorded", ["--recorded-depth"]), ("adaptive", []))

    # When only the depth fit changes, the triangles are identical in
    # both runs. Reuse exact triangle IDs and barycentric coordinates.
    # Registration can change the connectivity. In that case stratify
    # over each surface's area with the same sequence of random numbers.
    choices = {}
    def sample(tri, seed, topology):
        u, v, w = tri.astype(float).transpose(1, 0, 2)
        areas = .5*np.linalg.norm(np.cross(v-u, w-u), axis=1)
        total = areas.sum()
        rng = np.random.default_rng(seed)
        count = 48000
        layout = seed, topology
        positions = (np.arange(count) + rng.random(count)) * (total/count)
        reused = layout in choices
        if not reused:
            choices[layout] = np.minimum(len(tri)-1, np.searchsorted(np.cumsum(areas), positions))
        f = choices[layout]
        x, y = rng.random((2, len(f)))
        x = np.sqrt(x)
        samples = u[f] + x[:, None] * ((1-y)[:, None]*(v[f]-u[f]) + y[:, None]*(w[f]-u[f]))
        return np.ascontiguousarray(samples, dtype=np.float32), float(total), reused

    summary = dict(test="pair", source=path.name, period=period)
    first = {}
    for fold, archive in enumerate(recordings(path, period)):
        for key, flags in methods:
            tri, h = study(engine, "study", archive, flags, surface="triangles")
            fit = h.get("depth_fit", {"adjusted_frames": 0, "verified_vertices": 0})
            if not fold:
                first[key] = (tri, fit, h["connectivity"])
                continue
            previous, old_fit, connectivity = first.pop(key)
            a, a_area, a_reuse = sample(previous, 2677, connectivity)
            b, b_area, b_reuse = sample(tri, 4051, h["connectivity"])
            distance = np.r_[near_surface(a, tri), near_surface(b, previous)]
            summary[key] = dict(**error_stats(distance), area_mm2=[a_area, b_area], reused=[a_reuse, b_reuse],
                                within_025=float(np.mean(distance <= .25)),
                                aligned_frames=[old_fit["adjusted_frames"], fit["adjusted_frames"]],
                                verified_vertices=[old_fit["verified_vertices"], fit["verified_vertices"]])
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path, default=ENGINE)
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--frames", type=int, help="Number of simulated views per shape (default 550)")
    parser.add_argument("--seed", action="append", type=int)
    parser.add_argument("--block", type=Path, help="Local reference recording with fixed test regions")
    parser.add_argument("--turn", action="append", type=Path, help="Separate block turns, base first. Include the local reference block.")
    parser.add_argument("--legacy-6mm", action="store_true", help="Correct old fixed 6 mm turntable recordings for --turn")
    parser.add_argument("--pair", type=Path, action="append", help="Compare two disjoint meshes from this NPZ")
    parser.add_argument("--split", type=int, action="append", help="Split --block and --pair into alternating groups of N frames")
    parser.add_argument("--spacing", type=float, default=.5)
    args = parser.parse_args()
    if not args.simulate and not args.block and not args.pair and not args.turn:
        parser.error("Supply --simulate, --block, --turn or --pair")
    if args.frames is not None and (not args.simulate or args.frames < 1):
        parser.error("--frames requires --simulate and a positive view count")
    if args.legacy_6mm and not args.turn:
        parser.error("--legacy-6mm requires --turn")
    if any(period < 1 or period >= 1600 for period in args.split or []):
        parser.error("Use positive splits below 1600 frames")
    ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)
    exe = args.engine.resolve(strict=True)
    if args.block:
        for row in block(exe, args.block.resolve(strict=True), args.spacing):
            print(json.dumps(row, allow_nan=False), flush=True)
        for period in args.split or []:
            print(json.dumps(repeatability(exe, args.block, period), allow_nan=False), flush=True)
    for path in args.pair or []:
        for period in args.split or [72]:
            print(json.dumps(paired_surfaces(exe, path, period), allow_nan=False), flush=True)
    if args.turn:
        for row in separate_turns(exe, args.turn, args.legacy_6mm):
            print(json.dumps(row, allow_nan=False), flush=True)
    if args.simulate:
        for seed in args.seed or (1891, 9257, 3373):
            for shape in ("face", "arc", "ripple", "bead", "steps", "groove", "freeform"):
                print(json.dumps(synthetic(exe, shape, seed, args.frames or 550), allow_nan=False), flush=True)
