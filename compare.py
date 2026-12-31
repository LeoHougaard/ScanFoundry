# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare two meshes in a shared mm coordinate system, without alignment."""
import argparse
import json
from pathlib import Path
from fusion import priority
import numpy as np
from vtkmodules.vtkIOPLY import vtkPLYReader
from vtkmodules.vtkFiltersCore import vtkImplicitPolyDataDistance
from vtkmodules.util.numpy_support import vtk_to_numpy


def load(path):
    reader = vtkPLYReader()
    reader.SetFileName(str(path))
    reader.Update()
    if not reader.GetOutput().GetNumberOfPolys():
        raise ValueError(f"No triangles in {path}")
    return reader.GetOutput()


def measure(mesh, reference):
    distance = vtkImplicitPolyDataDistance()
    distance.SetInput(reference)
    vertices = vtk_to_numpy(mesh.GetPoints().GetData())
    values = np.abs(np.fromiter((distance.EvaluateFunction(v) for v in vertices),float,len(vertices)))
    return dict(vertices=len(values),median_mm=float(np.median(values)),p95_mm=float(np.percentile(values,95)),
                max_mm=float(values.max()),above_0_2_mm=int(np.sum(values>.2)))


if __name__=="__main__":
    priority()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result',type=Path)
    parser.add_argument('reference',type=Path)
    args=parser.parse_args()
    a,b = load(args.result),load(args.reference)
    print(json.dumps(dict(result_to_reference=measure(a,b),reference_to_result=measure(b,a)),indent=2))
