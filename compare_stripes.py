# SPDX-License-Identifier: AGPL-3.0-or-later
"""Measure native laser reconstructions on saved stereo bursts. No USB."""
import argparse
import json
import os
from pathlib import Path
import struct
import subprocess
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
from inspire import DIRECT
from native_engine import ENGINE
from laser import apply,fit,nearest,cv2
from validate_recordings import near_surface
from study import geometry


def replay(exe,path,metal=True,original=False,budget=None,*,recover=False):
    args=[exe,'replay',path,'--geometry']
    if metal:args.append('--metal')
    if original:args.append('--original-stripes')
    if recover:args.append('--recover-faint')
    if budget:
        if budget not in ('part','uniform','auto'):raise ValueError('Invalid replay budget')
        args.append('--'+budget+'-budget')
    result=subprocess.run(args,capture_output=True,timeout=180,
                          creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    header,_,payload=result.stdout.partition(b'\n')
    info=json.loads(header)
    if not info['ok']:raise ValueError(info['error'])
    if payload[:4]!=b'IFR1':raise ValueError('Missing replay geometry')
    frames=[];pos=4
    while pos<len(payload):
        index,m,n=struct.unpack_from('<dII',payload,pos)
        pos+=16
        dots=np.frombuffer(payload,'<f8',3*m,pos).reshape(-1,3)
        pos+=24*m
        xyz=np.frombuffer(payload,'<f4',3*n,pos).reshape(-1,3)
        pos+=12*n
        frames.append((int(index),dots,xyz))
    if len(frames)!=info['processed'] or pos!=len(payload):raise ValueError('Partial stereo replay')
    return frames,info


def pose(dots,poses,markers):
    if len(dots)<4:return
    best=0
    for p in poses[::20]:
        q=apply(dots,p)
        i,j=nearest(q,markers,2.5)
        if len(i)<4:continue
        score=len(i)-np.mean(np.linalg.norm(q[i]-markers[j],axis=1))/5
        if score>best:best=score;B=p
    if best==0:return
    for cutoff in [3.,1.,.6]:
        i,j=nearest(apply(dots,B),markers,cutoff)
        if len(i)<4:return
        B=fit(dots[i],markers[j])
    return B


def compare(exe,path,reference,metal=True,*,budget=False):
    with np.load(reference,allow_pickle=False) as data:
        markers=data['markers'];poses=data['poses'].astype(float)
    center=markers.mean(0)
    normal=np.linalg.svd(markers-center,full_matrices=False)[2][-1]
    if normal@center>0:normal=-normal
    # Same reference surface for both sets. The source pass is distinct
    # from the short burst and uses the original extraction algorithm.
    result=subprocess.run([exe,'study',reference,'--object','metal','--estimator','balanced'],
                           capture_output=True,timeout=180,creationflags=subprocess.CREATE_NO_WINDOW)
    header,_,payload=result.stdout.partition(b'\n')
    info=json.loads(header)
    if not info['ok']:raise ValueError(info['error'])
    v,t=geometry(payload,info['triangles'])
    original,a=replay(exe,path,metal,not budget,'uniform' if budget else None)
    refined,b=replay(exe,path,metal,False,'part' if budget else None)
    batches=[];accepted=0;unpaired=0
    for (k,dots,x),(j,dots2,y) in zip(original,refined,strict=True):
        if k!=j or not np.array_equal(dots,dots2):raise RuntimeError('Marker identity changed')
        if len(x)!=len(y):
            unpaired+=1
            continue
        p=pose(dots,poses,markers)
        if p is None:continue
        accepted+=1
        X=apply(x,p);Y=apply(y,p)
        def crop(Z):
            h=(Z-center)@normal
            return (h>2)&(h<94)&(np.linalg.norm(Z-center-h[:,None]*normal,axis=1)<60)
        mask=crop(X)
        batches.append((X[mask],Y[crop(Y) if budget else mask]))
    if not batches:raise ValueError('No paired frames aligned to reference')
    points=[np.concatenate(q) for q in zip(*batches)]
    if min(map(len,points))<100:raise ValueError('Too few points in test region')
    if len(points[0])>1000000:raise ValueError('Choose a shorter stereo burst for comparison.')
    metrics={}
    labels=['uniform','part'] if budget else ['original','refined']
    for key,pts in zip(labels,points):
        # Bound the memory spent on candidate triangles for a large replay.
        if len(pts)>1000000:raise ValueError('Choose a shorter stereo burst for comparison.')
        distance=np.concatenate([near_surface(np.ascontiguousarray(pts[i:i+50000],dtype=np.float32),v[t])
                                 for i in range(0,len(pts),50000)])
        good=distance<=.25
        cells=np.floor(pts[good]/.30).astype(np.int32)
        metrics[key]=dict(tested=len(pts),near_025=int(good.sum()),
                          supported_cells_030mm=len(np.unique(cells,axis=0)),
                          median_mm=round(float(np.median(distance)),5),
                          p90_mm=round(float(np.percentile(distance,90)),5),
                          p95_mm=round(float(np.percentile(distance,95)),5),
                          within_025=round(float(np.mean(distance<=.25)),5),
                          within_04=round(float(np.mean(distance<=.4)),5))
    return dict(stereo=path.name,reference=reference.stem,metal=metal,
                frames=len(original),unpaired=unpaired,aligned=accepted,
                samples=[a['samples'],b['samples']],part_priority_frames=b.get('part_priority_frames',0),**metrics)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('stereo',type=Path)
    cli.add_argument('reference',type=Path)
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--standard',action='store_true')
    cli.add_argument('--budget',action='store_true')
    args=cli.parse_args()
    print(json.dumps(compare(args.engine,args.stereo,args.reference,not args.standard,budget=args.budget),indent=2))
