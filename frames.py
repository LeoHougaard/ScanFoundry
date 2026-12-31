# SPDX-License-Identifier: AGPL-3.0-or-later
"""Read settled Revo Scan 6 projects. Coordinates stay in Revo world mm."""
import os
import shutil
import sqlite3
import struct
import tempfile
from contextlib import contextmanager, closing
from pathlib import Path
import numpy as np
import pointyoink_frames as upstream

ROOT = Path(os.environ.get("APPDATA", ".")) / "Revopoint/RevoScan6/Projects"
RESERVE = 100_000_000_000


def projects():
    items = []
    for path in ROOT.glob("*/*.revox"):
        cache = path.parent / "cache" / upstream.NAME
        if not cache.is_file() or cache.stat().st_size < 8192:
            continue
        with cache.open('rb') as fp:
            page = fp.read(4096)
        mode = 'Laser' if b'Frame_Attr_points' in page else 'Depth' if b'Frame_Attr_rgbd' in page else None
        if mode:
            items.append((path, mode))
    return sorted(items, key=lambda x: x[0].stat().st_mtime_ns, reverse=True)


def signature(path):
    return [(p.stat().st_size, p.stat().st_mtime_ns) if p.exists() else None
            for p in (path, Path(str(path)+'-wal'), path.parents[1]/'raw_preview.ply')]


@contextmanager
def snapshot(folder):
    path = folder/'cache'/upstream.NAME
    before = signature(path)
    with tempfile.TemporaryDirectory(prefix='inspire-') as tmp:
        if before[1] and before[1][0] > 32:
            # PointYoink makes a private copy of the database and its write-ahead log.
            if shutil.disk_usage(tmp).free < RESERVE + before[0][0] + 3*before[1][0] + 100_000_000:
                raise ValueError("Too little space for a temporary copy of this project and journal.")
            db = upstream._open(path, tmp)
        else:
            if before[0][0] > 1_500_000_000:
                raise ValueError("This build accepts datasets up to 1.5 GB in memory.")
            with path.open("rb") as h:
                data = bytearray(before[0][0])
                if h.readinto(data) != len(data) or data[:16] != upstream.MAGIC:
                    raise ValueError("Unrecognized or changing project file.")
            data[:16] = upstream.SQLITE
            data[18:20] = b'\x01\x01'  # No WAL in this isolated in-memory image.
            db = sqlite3.connect(":memory:")
            db.deserialize(data)
            del data
        with closing(db):
            if signature(path) != before:
                raise ValueError("Scan changed during copy. Finish saving and retry.")
            db.execute("pragma trusted_schema=off")
            db.execute("pragma query_only=on")
            if db.execute("select version from FrameVersion").fetchone() != (2,):
                raise ValueError("Only FrameVersion 2 has been checked.")
            yield db
            if signature(path) != before:
                raise ValueError("Scan changed during reconstruction. Retry after closing the project.")


def laser(blob):
    if len(blob) < 24:
        raise ValueError("Short laser record.")
    version, n, flag, size = struct.unpack_from("<4I", blob)
    if version != 4 or flag or size != 12*n+8 or len(blob) < 24+12*n:
        raise ValueError("Unsupported laser record layout.")
    return np.frombuffer(blob, '<f4', 3*n, 24).reshape(n, 3)


def depth(blob, cal):
    z = upstream.depth_image_v2(blob)
    y, x = np.nonzero(z)
    w, h, fx, _, cx, _, fy, cy, *_ = cal
    d = z[y,x].astype(np.float32) / upstream.SCALE
    return np.column_stack(((x*w/z.shape[1]-cx)*d/fx, (y*h/z.shape[0]-cy)*d/fy, d)).astype('f4')


def records(db, folder):
    tables = {r[0] for r in db.execute("select name from sqlite_master where type='table'")}
    points = 'Frame_Attr_points' in tables
    source = 'Frame_Attr_points' if points else 'Frame_Attr_rgbd'
    if source not in tables:
        raise ValueError("No laser or depth frames here. Select a saved scan, not a merge.")
    if not points:
        cal = struct.unpack('<HH9f', (folder/'param/Pl.bin').read_bytes())
    pose = 'table_pose_optimized' if 'table_pose_optimized' in tables and db.execute(
        'select count(*) from table_pose_optimized').fetchone()[0] == db.execute(
        'select count(*) from Frame_Attr_pose').fetchone()[0] else 'Frame_Attr_pose'
    sql = f'select f.id,f.data,p.data from {source} f left join {pose} p using(id) order by f.id'
    for fid, blob, matrix in db.execute(sql):
        if matrix is None or len(matrix) != 132:
            raise ValueError(f"Missing or invalid pose at frame {fid}.")
        m = np.frombuffer(matrix, '<f8', 16, 4).reshape(4, 4)
        if not np.isfinite(m).all() or np.max(np.abs(m[3]-[0,0,0,1]))>1e-5:
            raise ValueError(f"Invalid transform at frame {fid}.")
        yield laser(blob) if points else depth(blob, cal), m[:3].astype('f4')


def preview(folder):
    path = folder/'raw_preview.ply'
    if path.exists():
        from vtkmodules.vtkIOPLY import vtkPLYReader
        from vtkmodules.util.numpy_support import vtk_to_numpy
        reader = vtkPLYReader()
        reader.SetFileName(str(path))
        reader.Update()
        data = reader.GetOutput()
        if data.GetNumberOfPoints():
            return vtk_to_numpy(data.GetPoints().GetData()).copy()
    return None
