# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare newly recovered faint stripes to one or two separate saved meshes."""
import json
import subprocess
import numpy as np
from compare_stripes import apply,pose,replay,near_surface
from study import geometry


def _native(engine,args):
    r=subprocess.run([engine,*args],capture_output=True,timeout=180,
        creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS|subprocess.CREATE_NO_WINDOW)
    header,_,data=r.stdout.partition(b'\n')
    if not header:raise RuntimeError('No response during offline reference alignment.')
    info=json.loads(header)
    if r.returncode or not info.get('ok'):raise ValueError(info.get('error','Cannot prepare reference.'))
    return info,data


def _distances(engine,path,points):
    info,data=_native(engine,['study',path,'--object','metal'])
    v,t=geometry(data,info['triangles'])
    tri=v[t]
    q=np.ascontiguousarray(points,np.float32)
    return np.concatenate([near_surface(q[i:i+40000],tri) for i in range(0,len(q),40000)])


def _stats(dist,points):
    good=dist<=.25
    cells=np.floor(points[good]/.30).astype(np.int32)
    s=dict(points=len(dist),within_025_count=int(good.sum()),
           supported_cells_030mm=len(np.unique(cells,axis=0)),beyond_1mm=int(np.sum(dist>1.)))
    if len(dist):
        s.update(median_mm=round(float(np.median(dist)),5),
                 p95_mm=round(float(np.percentile(dist,95)),5),
                 within_025=round(float(np.mean(good)),5),within_045=round(float(np.mean(dist<=.45)),5))
    return s


def measure(engine,path,reference,second=None):
    """Hold the packet, marker fit and object region fixed across both detectors."""
    if second and reference.resolve()==second.resolve():
        raise ValueError('Select two distinct reference scans.')
    if any(path.name==p.stem+'_stereo.bin' for p in (reference,second) if p):
        raise ValueError('Do not compare a burst with a reconstruction from the same scan.')
    with np.load(reference,allow_pickle=False) as data:
        markers=data['markers'];poses=data['poses'].astype(float)
    c=markers.mean(0)
    n=np.linalg.svd(markers-c,full_matrices=False)[2][-1]
    if n@c>0:n=-n
    if np.std((markers-c)@n)>.4:raise ValueError('The reference needs a flat marker plate.')
    baseline,_=replay(engine,path,True)
    updated,metadata=replay(engine,path,True,recover=True)
    batches=[];aligned=0;kept=0
    for (a,dots,x),(b,dots2,y) in zip(baseline,updated,strict=True):
        if a!=b or not np.array_equal(dots,dots2) or not np.array_equal(x,y[:len(x)]):
            raise ValueError('Faint recovery changed the original stereo detections.')
        kept+=len(x)
        p=pose(dots,poses,markers)
        if p is None:continue
        aligned+=1
        q=apply(y,p)
        h=(q-c)@n
        r=np.linalg.norm(q-c-h[:,None]*n,axis=1)
        valid=(h>2)&(h<94)&(r<60)
        batches.append(np.column_stack((np.arange(len(y))[valid]>=len(x),q[valid])))
    if not batches:raise ValueError('No frames aligned with the reference.')
    raw=np.concatenate(batches)
    if not 100<=len(raw)<=1000000:raise ValueError('Expected 100 to 1,000,000 object samples.')
    extra=raw[:,0].astype(bool);points=raw[:,1:]
    def scores(d):
        return dict(existing=_stats(d[~extra],points[~extra]),added=_stats(d[extra],points[extra]),
                    combined=_stats(d,points))
    d=_distances(engine,reference,points)
    result=dict(stereo=path.name,reference=reference.stem,processed=len(updated),aligned=aligned,
                unchanged_detections=kept,extra_before_sampling=metadata['extra_before_sampling'],
                primary=scores(d),interpretation='Surface agreement before the live frame budget. '
                'Repeated samples are correlated. Missing surfaces also increase the distance.')
    if second:
        info,_=_native(engine,['block',second,'--add',reference])
        transfer=np.asarray(info['pass_to_base'][0])
        other=_distances(engine,second,apply(points,transfer))
        missed=extra&(d>.45)
        result.update(second_reference=second.stem,marker_rms_mm=info['alignment_rms_mm'],
                      overlap=info['part_overlap'],secondary=scores(other),
                      nearer_of_two=scores(np.minimum(d,other)),
                      secondary_on_additions_beyond_045_of_primary=_stats(other[missed],points[missed]))
        result['interpretation']+=' The nearer of two references is an optimistic coverage check.'
    return result
