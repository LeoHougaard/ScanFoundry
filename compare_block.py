# SPDX-License-Identifier: AGPL-3.0-or-later
"""Reproduce the block check on existing point clouds and in-memory meshes."""
import argparse
import json
import os
from pathlib import Path
import subprocess
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from block import measure
from inspire import find
from native_engine import ENGINE
from study import reconstruct


def compare(path,engine,reference,preset):
    def native(mesh):
        cmd=[engine,'block',path,'--nominal',*map(str,reference),'--base','support']
        if mesh:cmd.extend(['--reconstruct',preset])
        run=subprocess.run(cmd,capture_output=True,timeout=180,
                           creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS|subprocess.CREATE_NO_WINDOW)
        out=json.loads(run.stdout)
        if run.returncode or not out.get('ok'):raise RuntimeError(out.get('error','Block check failed.'))
        return out
    name=path.stem
    result=dict(source=name)
    for mode in ['raw','mesh']:
        mesh=None
        if mode=='mesh':
            mesh,metrics=reconstruct(engine,path,['--object',preset])
            result['topology']={k:metrics[k] for k in
                 ('spacing_mm','triangles','largest_percent','components','boundary_edges','nonmanifold_edges')}
        old=measure(path,reference,mesh=mesh,method='legacy')
        updated=native(mode=='mesh')
        if mode=='mesh' and updated['in_memory_mesh']['triangles']!=result['topology']['triangles']:
            raise ValueError('Reconstruction changed on repeat.')
        # The independent Python fit uses the initial grid only. The reported
        # native measurement combines nine fits. Compare matching grid origins.
        # Reference sizes are deliberately unrelated.
        oracle=measure(path,[11,23,57],mesh=mesh,method='faces',base='support')
        a=[v['first_grid_mm'] for v in updated['dimensions']]
        b=[v['mm'] for v in oracle['dimensions']]
        crosscheck=round(max(abs(x-y) for x,y in zip(a,b)),5) if len(a)==len(b)==3 else None
        result[mode]=dict(legacy=old,faces=updated,first_grid_mm=a,python_check_mm=b,
                          max_implementation_delta_mm=crosscheck)
    return result


def benchmark(engine,files,reference=(25.,50.,75.),preset='metal'):
    runs=[compare(p,engine,reference,preset) for p in files]
    summaries={}
    for mode in ['raw','mesh']:
        use=[r for r in runs if all(len(r[mode][m]['dimensions'])==3 for m in ('legacy','faces'))]
        group=dict(complete_pairs=len(use),excluded=[r['source'] for r in runs if r not in use])
        if use:
            for m in ('legacy','faces'):
                errors=np.array([d['difference_mm'] for r in use for d in r[mode][m]['dimensions']])
                group[m]=dict(count=len(errors),mean_absolute_difference_mm=round(float(abs(errors).mean()),5),
                              max_absolute_difference_mm=round(float(abs(errors).max()),5))
        summaries[mode]=group
    return dict(reference_mm=sorted(reference),preset=preset,
                interpretation='The same recorded geometry, measured twice. Nominal sizes are not a calibration standard.',
                summaries=summaries,recordings=runs)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scans',nargs='+')
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--nominal',type=float,nargs=3,default=[25.,50.,75.])
    cli.add_argument('--preset',default='metal')
    a=cli.parse_args()
    print(json.dumps(benchmark(a.engine,[find(p) for p in a.scans],a.nominal,a.preset),indent=2))
