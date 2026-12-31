# SPDX-License-Identifier: AGPL-3.0-or-later
"""Paired replay against separated views of the moving scene, entirely offline."""
import argparse
import io
import json
import os
from pathlib import Path
import subprocess
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from compare_stripes import replay
from inspire import DIRECT
from native_engine import ENGINE
from study import geometry
from validate_recordings import read_views,near_surface,cv2


def reference(exe,m,pose,err,xyz,train):
    stream=io.BytesIO()
    pts=[x for x,keep in zip(xyz,train) if keep]
    np.savez(stream,markers=m,poses=pose[train].astype('<f4'),errors=err[train].astype('<f8'),
             lengths=np.array(list(map(len,pts)),'<i4'),xyz=np.concatenate(pts))
    r=subprocess.run([exe,'study','-','--cut','--estimator','balanced','--confidence','1',
                      '--pitch','.20','--support','1'],capture_output=True,
                     input=stream.getvalue(),timeout=180,
                     creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    header,_,payload=r.stdout.partition(b'\n')
    info=json.loads(header)
    if not info['ok']:raise ValueError(info['error'])
    v,t=geometry(payload,info['triangles'])
    return v[t]


def uniform(xyz):
    if len(xyz)<=1550:return xyz
    return xyz[np.arange(1550)*len(xyz)//1550]


def score(dist):
    if not len(dist):return dict(n=0)
    return dict(n=len(dist),median_mm=round(float(np.median(dist)),5),
                p90_mm=round(float(np.percentile(dist,90)),5),
                p95_mm=round(float(np.percentile(dist,95)),5),
                within_025=round(float(np.mean(dist<=.25)),5),
                within_04=round(float(np.mean(dist<=.4)),5))


def paired_view(exe,path,exclusion=.12):
    # IFR1 recordings contain packet indices. IFV1 contains timestamps.
    # Recover an exact correspondence by comparing the *entire* original
    # view, decimated just as the old recorder did. Never interpolate poses.
    if not path.name.endswith('_stereo.bin'):raise ValueError('Use a *_stereo.bin file with a companion view journal.')
    stem=path.name[:-11]
    stats=json.loads((path.parent/(stem+'.json')).read_text())
    report=dict(source=stem,preset=stats['preset'],metal=stats['metal'],exclude_seconds=exclusion)
    if stats.get('profile','factory')!='factory':
        return dict(**report,excluded='Only factory geometry can be matched to this replay.')
    m,t,poses,e,xyz=read_views(path.parent/(stem+'_views.bin'),exe)
    center=m.mean(0)
    normal=np.linalg.svd(m-center,full_matrices=False)[2][-1]
    if normal@center>0:normal=-normal
    report['marker_rms_mm']=round(float(np.std((m-center)@normal)),5)
    report['tracked_views']=len(t)
    if report['marker_rms_mm']>.4:
        return dict(**report,excluded='No reliable marker plate for the object crop.')
    by_view={}
    for i,x in enumerate(xyz):
        if len(x)<40:continue
        key=x.tobytes()
        by_view[key]=None if key in by_view else i
    orig,_=replay(exe,path,stats['metal'],True)
    refined,_=replay(exe,path,stats['metal'],False)
    pairs=[];ids=[];unpaired=0
    for (a,d,x),(b,d2,y) in zip(orig,refined,strict=True):
        if a!=b or not np.array_equal(d,d2):raise ValueError('The marker observations changed between replays.')
        if len(x)!=len(y):
            unpaired+=1
            continue
        i=by_view.get(uniform(x).tobytes())
        if i is None or i in ids:continue
        p=poses[i]
        X=x@p[:,:3].T+p[:,3]
        Y=y@p[:,:3].T+p[:,3]
        mid=(X+Y)*.5
        h=(mid-center)@normal
        r=np.linalg.norm(mid-center-h[:,None]*normal,axis=1)
        use=(h>2)&(h<95)&(r<63)
        pairs.append(np.stack((X[use],Y[use]),axis=1))
        ids.append(i)
    report.update(stereo_frames=len(orig),matched=len(ids),unpaired=unpaired)
    if len(ids)<5:return dict(**report,excluded='Too few exact frame matches.')
    train=np.min(abs(t[:,None]-t[ids]),axis=1)>exclusion
    report.update(reference_views=int(train.sum()))
    if train.sum()<30:return dict(**report,excluded='Too few independent training views.')
    tri=reference(exe,m,poses,e,xyz,train)
    samples=np.concatenate(pairs).astype('<f4')
    if len(samples)<500:return dict(**report,excluded='Too few paired object points.')
    if len(samples)>1000000:raise ValueError('Use a shorter recording.')
    # Choose one pair per cell using the midpoint and a fixed permutation.
    # The choice is shared across the two algorithms, with no target sizes.
    order=np.random.default_rng(184).permutation(len(samples))
    cells=np.floor(samples[order].mean(axis=1)/.30).astype(np.int32)
    _,first=np.unique(cells,axis=0,return_index=True)
    selected=order[first]
    ref=samples.reshape(-1,3)
    distances=np.concatenate([near_surface(ref[i:i+50000],tri) for i in range(0,len(ref),50000)]).reshape(-1,2)
    report['reference_triangles']=len(tri)
    for i,key in enumerate(('original','refined')):
        report[key]=dict(all=score(distances[:,i]),cells=score(distances[selected,i]))
    starts=np.cumsum([0]+[len(r) for r in pairs])
    frame_diffs=[]
    for a,b in zip(starts,starts[1:]):
        if b-a<50:continue
        frame_diffs.append(np.median(distances[a:b,1])-np.median(distances[a:b,0]))
    report['frames_with_50_points']=len(frame_diffs)
    report['frames_lower_median']=int(np.sum(np.asarray(frame_diffs)<0))
    return report


def compare_views(exe,paths,exclusion=.12):
    cv2.setNumThreads(1)
    if not (.05<=exclusion<=2):raise ValueError('Use a gap of 0.05 to 2.0 seconds.')
    records=[paired_view(exe,p,exclusion) for p in paths]
    valid=[r for r in records if 'excluded' not in r]
    summary=dict(used=len(valid),excluded=len(records)-len(valid))
    if valid:
        summary.update(paired_frames=sum(r['matched'] for r in valid),
                       tested_points=sum(r['original']['all']['n'] for r in valid))
        for region in ['all','cells']:
            result={}
            for k in ['median_mm','p90_mm','p95_mm','within_025','within_04']:
                values=np.array([[r[mode][region][k] for mode in ('original','refined')] for r in valid])
                lower=values[:,0]>values[:,1]
                improved=lower if k.endswith('_mm') else values[:,1]>values[:,0]
                result[k]=dict(improved=int(sum(improved)),mean=values.mean(axis=0).round(5).tolist())
            summary[region]=result
    return dict(columns=['original','refined'],weighting='equal weight per recording',
                interpretation='Agreement to a mesh from other views, with shared marker poses. No absolute dimensions.',
                summary=summary,recordings=records)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('stereo',type=Path,nargs='*')
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--gap',type=float,default=.12)
    a=cli.parse_args()
    files=a.stereo or sorted(DIRECT.glob('*_stereo.bin'))
    if not files:cli.error('No stereo journals')
    print(json.dumps(compare_views(a.engine,files,a.gap),indent=2))
