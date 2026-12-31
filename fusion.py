# SPDX-License-Identifier: AGPL-3.0-or-later
"""INSPIRE 2 saved scans to triangle PLY, without vendor libraries."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["VTK_SMP_MAX_THREADS"] = "3"
import argparse
import ctypes as c
import datetime
import itertools
import json
from pathlib import Path
import shutil
import time
import numpy as np
from frames import projects, snapshot, preview, records, RESERVE
from gpu import GPU

OUTPUT = Path(__file__).resolve().parent.parent/'Exports'/'Inspire Fusion'
CAPACITY = 524288


def grid(points, pitch, mask=True):
    if not (0.08 <= pitch <= 3.0) or not np.isfinite(points).all():
        raise ValueError("Expected finite bounds and a spacing of 0.08 to 3 mm.")
    lower = np.floor(points.min(0)) - 3 - 3*pitch
    upper = np.ceil(points.max(0)) + 3 + 3*pitch
    span = upper - lower
    if np.max(span)>2000:
        raise ValueError("Unexpected scan extent. Check tracking or specify a box.")
    while True:
        dims = np.ceil(span/pitch).astype(np.int32)+1
        if dims.prod() <= 68_000_000:
            break
        pitch = round(pitch+0.01, 3)
    coarse = np.ceil(dims*pitch).astype(np.int32)+2
    if coarse.prod()>150_000_000:
        raise ValueError("Region too large. Specify a smaller box.")
    roi = np.zeros(tuple(coarse[::-1]), 'u1')
    if mask:
        ix = (points-lower).astype('i4')
        for offset in itertools.product(range(-2,3), repeat=3):
            x,y,z = (ix+offset).T
            roi[z,y,x] = 1
    else:
        roi[:] = 1
    return lower, dims, pitch, roi


def integrate(gpu, stream, region, support, log):
    lower, dims, pitch, roi = region
    n = int(dims.prod())
    field = gpu.buffer(n*8, zero=True)
    volume = gpu.buffer(n*4)
    mask = gpu.buffer(roi.nbytes)
    gpu.transfer(mask, roi)
    samples = np.empty((CAPACITY,4), 'f4')
    poses = np.empty((512,3,4), 'f4')
    params = (field, np.array([*dims,0],'i4'), np.array([*lower,1/pitch],'f4'),
              mask, np.array([*roi.shape[::-1],0],'i4'))

    def submit():
        if used:
            with gpu.upload(samples[:used]) as sb, gpu.upload(poses[:idx]) as pb:
                gpu.run('integrate', used, sb, pb, *params)

    count = total = used = idx = 0
    for points,m in stream:
        size = len(points)
        if size > CAPACITY:
            raise ValueError("Single frame exceeds the current batch limit.")
        if size+used>CAPACITY or idx==len(poses):
            submit()
            idx = used = 0
        poses[idx] = m
        samples[used:used+size,:3] = points
        samples[used:used+size,3] = idx
        idx += 1
        used += size
        total += size
        count += 1
        if count % 2000 == 0:
            log(f"{count:,} frames processed")
    submit()
    if not total:
        raise ValueError("Empty scan.")
    gpu.run('resolve', n, field, volume, c.c_int(round(support*64)))
    array = np.empty(tuple(dims[::-1]), 'f4')
    gpu.transfer(volume, array, read=True)
    return array, count, total


def surface(array, region, largest=False, smooth=False):
    from vtkmodules.vtkCommonDataModel import vtkImageData, vtkPolyData, vtkCellArray
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkFiltersCore import vtkFlyingEdges3D, vtkPolyDataConnectivityFilter, vtkPolyDataNormals
    from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy, numpy_to_vtkIdTypeArray
    lower,dims,pitch,_ = region
    image = vtkImageData()
    image.SetDimensions(*map(int,dims))
    image.GetPointData().SetScalars(numpy_to_vtk(array.ravel()))
    edges = vtkFlyingEdges3D()
    edges.SetInputData(image)
    edges.SetValue(0, 0)
    edges.ComputeNormalsOff()
    edges.Update()
    output = edges.GetOutput()
    if not output.GetNumberOfCells():
        raise ValueError("No surface found. Try a larger spacing or lower support.")
    vertices = vtk_to_numpy(output.GetPoints().GetData())
    faces = vtk_to_numpy(output.GetPolys().GetConnectivityArray()).reshape(-1,3)
    # Reject crossings to unknown space (sentinel 4). Each vertex lies on
    # one grid edge. Check both ends to avoid closing holes at the scan boundary.
    def supported(coords):
        x,y,z = coords.astype(np.int32).T
        return array[z,y,x] < 3
    valid = supported(np.floor(vertices)) & supported(np.ceil(vertices))
    faces = faces[valid[faces].all(axis=1)]
    if not len(faces):
        raise ValueError("No supported triangles. Increase spacing or lower support.")
    mesh = vtkPolyData()
    pts = vtkPoints()
    pts.SetData(numpy_to_vtk((vertices*pitch+lower).astype('f4'), deep=True))
    mesh.SetPoints(pts)
    cells = vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(faces.astype('i8').ravel(), deep=True))
    mesh.SetPolys(cells)
    if largest:
        conn = vtkPolyDataConnectivityFilter()
        conn.SetInputData(mesh)
        conn.SetExtractionModeToLargestRegion()
        conn.Update()
        mesh = conn.GetOutput()
    from vtkmodules.vtkFiltersCore import vtkCleanPolyData
    clean = vtkCleanPolyData()
    clean.SetInputData(mesh)
    clean.ConvertPolysToLinesOff()
    clean.ConvertLinesToPointsOff()
    clean.SetTolerance(0)
    stage = clean
    if smooth:
        from vtkmodules.vtkFiltersCore import vtkWindowedSincPolyDataFilter
        stage = vtkWindowedSincPolyDataFilter()
        stage.SetInputConnection(clean.GetOutputPort())
        stage.SetNumberOfIterations(20)
        stage.SetPassBand(.1)
        stage.BoundarySmoothingOff()
        stage.NormalizeCoordinatesOn()
    normals = vtkPolyDataNormals()
    normals.SetInputConnection(stage.GetOutputPort())
    normals.SplittingOff()
    normals.ConsistencyOff()
    normals.Update()
    result = normals.GetOutput()
    if not result.GetNumberOfPolys():
        raise ValueError("No nondegenerate triangles.")
    return result


def reconstruct(path, pitch=.2, support=2, largest=False, box=None, log=print, smooth=False):
    if not 0.1 <= support <= 100:
        raise ValueError("Support must be between 0.1 and 100.")
    start = time.perf_counter()
    folder = path.parent
    with snapshot(folder) as db, GPU() as gpu:
        gpu.setup()
        pts = preview(folder) if box is None else np.array(box,dtype='f4').reshape(2,3)
        mode = "preview vicinity" if box is None else "box with padding"
        if pts is None:
            mode = "sampled bounds"
            sample = []
            for i,(xyz,m) in enumerate(records(db,folder)):
                if i%10==0 and len(xyz):
                    sample.append(xyz[::32]@m[:,:3].T + m[:,3])
            if not sample:
                raise ValueError("No preview or valid samples.")
            pts = np.concatenate(sample)
        region = grid(pts, pitch, mode=="preview vicinity")
        log(f"{gpu.name}  /  {region[2]:.2f} mm  /  {mode}")
        ready = time.perf_counter()
        array, count, total = integrate(gpu, records(db,folder), region, support, log)
    fused = time.perf_counter()
    log(f"{count:,} frames  /  {total:,} samples. Extracting surface...")
    mesh = surface(array, region, largest, smooth)
    end = time.perf_counter()
    report = dict(project=path.stem, gpu=gpu.name, frames=count, samples=total,
                  requested_mm=pitch, spacing_mm=region[2], support=support, region=mode,
                  box=box, largest=largest, smooth=smooth, vertices=mesh.GetNumberOfPoints(),
                  triangles=mesh.GetNumberOfPolys(), bounds_mm=mesh.GetBounds(),
                  setup_s=round(ready-start,3), decode_and_fuse_s=round(fused-ready,3),
                  surface_s=round(end-fused,3), elapsed_s=round(end-start,3))
    return mesh, report


def save(mesh, report):
    from vtkmodules.vtkIOPLY import vtkPLYWriter
    OUTPUT.mkdir(parents=True, exist_ok=True)
    estimate = 24*mesh.GetNumberOfPoints()+13*mesh.GetNumberOfPolys()+100000
    if shutil.disk_usage(OUTPUT).free < RESERVE + estimate:
        raise ValueError("Saving would leave less than 100 GB free.")
    name = report['project']+'_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    dest = OUTPUT/(name+'.ply')
    writer = vtkPLYWriter()
    writer.SetInputData(mesh)
    writer.SetFileName(str(dest))
    writer.SetFileTypeToBinary()
    if not writer.Write() or writer.GetErrorCode() or dest.stat().st_size<100:
        raise OSError("PLY write failed.")
    dest.with_suffix('.json').write_text(json.dumps(report,indent=2))
    return dest


def priority():
    if os.name == 'nt':
        k = c.WinDLL('kernel32')
        k.GetCurrentProcess.restype = c.c_void_p
        k.SetPriorityClass(c.c_void_p(k.GetCurrentProcess()), 0x4000)


if __name__=="__main__":
    priority()
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scan', nargs='?', help='Project name or .revox path. Omit to list scans.')
    cli.add_argument('--pitch', type=float, default=.2)
    cli.add_argument('--support', type=float, default=2)
    cli.add_argument('--largest', action='store_true')
    cli.add_argument('--smooth', action='store_true')
    cli.add_argument('--box', nargs=6, type=float, metavar=('X0','Y0','Z0','X1','Y1','Z1'))
    cli.add_argument('--benchmark', action='store_true', help='Run without writing any results')
    args = cli.parse_args()
    if args.scan is None:
        for p,mode in projects():
            print(mode, p.stem)
    else:
        path = Path(args.scan)
        if not path.is_file():
            matches = [p for p,_ in projects() if p.stem==args.scan]
            if len(matches)!=1:
                cli.error('Specify a unique saved scan or the complete .revox path.')
            path = matches[0]
        mesh,report = reconstruct(path.resolve(),args.pitch,args.support,args.largest,args.box,smooth=args.smooth)
        print(json.dumps(report,indent=2))
        if not args.benchmark:
            print(save(mesh,report))
