# SPDX-License-Identifier: AGPL-3.0-or-later
"""Offline reconstruction experiments. No camera access or calibration changes."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import argparse
import ctypes
import json
import subprocess
import io
import time
from pathlib import Path
import numpy as np
from opencv_support import cv2
from inspire import DIRECT, find
from native_engine import ENGINE
from block import measure
from study import vertices

cv2.setNumThreads(1)



def artifact(kind,seed):
    """Visible surfaces, true outward normals and a signed distance function."""
    rng=np.random.default_rng(seed)
    pieces=[]
    def add(p,n):
        pieces.append((p,np.broadcast_to(n,p.shape)))
    if kind=='sphere':
        radius=rng.uniform(8,16)
        normals=rng.normal(size=(60000,3))
        normals/=np.linalg.norm(normals,axis=1)[:,None]
        normals=normals[normals[:,2]>-.3]
        mid=np.array([0,0,radius+3])
        add(mid+normals*radius,normals)
        def distance(p):return np.linalg.norm(p-mid,axis=1)-radius
    elif kind=='ring':
        outer=rng.uniform(12,19);inner=outer*rng.uniform(.35,.68);height=rng.uniform(6,15)
        angle=rng.uniform(-np.pi,np.pi,28000)
        unit=np.c_[np.cos(angle),np.sin(angle),np.zeros_like(angle)]
        for radius,side in [(outer,1),(inner,-1)]:
            p=radius*unit;p[:,2]=rng.uniform(3,3+height,len(p))
            add(p,unit*side)
        p=unit*np.sqrt(rng.uniform(inner**2,outer**2,len(unit)))[:,None]
        p[:,2]=3+height;add(p,[0,0,1])
        def distance(p):
            r=np.linalg.norm(p[:,:2],axis=1)
            d=np.c_[np.maximum(r-outer,inner-r),abs(p[:,2]-3-height/2)-height/2]
            return np.linalg.norm(np.maximum(0,d),axis=1)+np.minimum(d.max(axis=1),0)
    elif kind=='step':
        height=rng.uniform(8,17);rise=rng.uniform(.7,3.)
        boxes=[(np.array([0,0,3+height/2]),np.array([18,10,height/2])),
               (np.array([0,0,3+height+rise/2]),np.array([6,10,rise/2]))]
        for i,(mid,b) in enumerate(boxes):
            for j,sign in [(0,1),(0,-1),(1,1),(1,-1),(2,1)]:
                p=mid+rng.uniform(-1,1,(10000,3))*b;p[:,j]=mid[j]+sign*b[j]
                if i==0 and j==2:p=p[abs(p[:,0])>=6]
                add(p,np.eye(3)[j]*sign)
        def distance(p):
            def box(mid,b):
                d=abs(p-mid)-b
                return np.linalg.norm(np.maximum(0,d),axis=1)+np.minimum(d.max(axis=1),0)
            return np.minimum(*[box(*b) for b in boxes])
    else:raise ValueError(kind)
    p,n=map(np.concatenate,zip(*pieces))
    return p,n,distance


def simulated(path,kind,material,seed):
    """Independent ray noise, frame-correlated errors, grazing loss and outliers."""
    p,n,dist=artifact(kind,seed)
    rng=np.random.default_rng(seed+931)
    poses=[];points=[];errors=[];seen=np.zeros(len(p),bool)
    for i in range(200):
        angle=2*np.pi*i/200
        elev=.52+.27*np.sin(angle*3)
        eye=np.array([np.cos(angle)*np.cos(elev),np.sin(angle)*np.cos(elev),np.sin(elev)])*290
        z=-eye/290;x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
        R=np.stack([x,np.cross(z,x),z],axis=1)
        ids=rng.integers(0,len(p),1500)
        ray=eye-p[ids];ray/=np.linalg.norm(ray,axis=1)[:,None]
        facing=np.sum(n[ids]*ray,axis=1)
        prob=np.clip((facing-.12)*2,0,1)
        if material=='sparse':prob*=.23
        if material=='reflective':prob*=.08+.78*np.exp(-((facing-.7)/.16)**2)
        keep=rng.random(len(ids))<prob
        ids=ids[keep];ray=ray[keep]
        # Remove self-occluded samples from the bore and shoulder.
        if kind!='sphere':
            clear=np.ones(len(ids),bool)
            for step in (1,3,5,8,11,14,17,20,24,29):
                clear&=dist(p[ids]+step*ray)>-.02
            ids=ids[clear];ray=ray[clear]
        seen[ids]=True
        sigma=.07 if material=='matte' else .19
        e=rng.uniform(.04,.22) if rng.random()>.10 else .4
        noise=rng.normal(0,sigma,len(ids))
        if material!='matte':noise+=rng.normal(0,1.2,len(ids))*(rng.random(len(ids))<.055)
        q=p[ids]+noise[:,None]*ray+rng.normal(0,e*.5,3)
        points.append((q-eye)@R);poses.append(np.c_[R,eye]);errors.append(e)
    np.savez(path,xyz=np.concatenate(points).astype('<f4'),poses=np.asarray(poses,'<f4'),
             errors=np.asarray(errors,'<f8'),lengths=np.array(list(map(len,points)),'<i4'),
             markers=np.array([[-28,17,0],[27,19,0],[-21,-24,0],[26,-27,0],[3,28,0]],'<f8'))
    return p[seen][::2],dist


def trial(exe,path,params,reference=None):
    method,confidence,pitch,support=params
    args=[exe,'study','-' if reference else path,'--surfels','--pitch',str(pitch),'--support',str(support),
          '--estimator',method,'--confidence',str(confidence)]
    if reference is None:args.append('--part')
    begin=time.perf_counter()
    r=subprocess.run(args,input=path.getvalue() if reference else None,creationflags=subprocess.CREATE_NO_WINDOW,capture_output=True,timeout=90)
    header,_,data=r.stdout.partition(b'\n')
    out=json.loads(header)
    elapsed=time.perf_counter()-begin
    if not out['ok']:return dict(error=out['error'])
    v=vertices(data,out['triangles'])
    result={k:out[k] for k in ['triangles','boundary_edges','nonmanifold_edges','components','largest_percent','spacing_mm']}
    result.update(seconds=round(elapsed,4))
    if reference is None:
        # Keep historical reference runs reproducible across fit changes.
        info=measure(path,[25,50,75],mesh=v,method='legacy')
        result['dimensions']=info['dimensions']
        return result
    ref,distance=reference
    signed=distance(v)
    tree=cv2.flann_Index(np.ascontiguousarray(v,np.float32),dict(algorithm=4,leaf_max_size=12))
    _,sq=tree.knnSearch(np.ascontiguousarray(ref,np.float32),1,params=dict(checks=-1))
    result.update(p95_mm=float(np.percentile(abs(signed),95)),median_mm=float(np.median(abs(signed))),
                  bias_mm=float(np.median(signed)),within_04=float(np.mean(sq<.16)),
                  missed_p95_mm=float(np.percentile(np.sqrt(sq),95)))
    return result


def run():
    cli=argparse.ArgumentParser()
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--report',type=Path,required=True)
    cli.add_argument('--seed-count',type=int,default=1)
    cli.add_argument('--stop-at',type=float,required=True,help='Local Unix timestamp for cutoff')
    cli.add_argument('--pause',type=float,default=1.)
    cli.add_argument('--blocks',nargs='*',default=[])
    args=cli.parse_args()
    if not args.engine.is_file():raise FileNotFoundError(args.engine)
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(),0x40)
    done=set()
    if args.report.exists():
        for row in args.report.read_text().splitlines():
            if 'error' not in json.loads(row):done.add(json.loads(row)['key'])
    plans=[('standard',0),('standard',.5),('robust',0),('robust',.5),('incidence',0),('incidence',.5)]
    def cases():
        for name in args.blocks:yield name,None
        for seed in range(args.seed_count):
            for mat in ('matte','sparse','reflective'):
                for kind in ('sphere','ring','step'):
                    yield f'{kind}-{mat}-{seed}',(kind,mat,seed)
    for case,spec in cases():
        reference=None
        for pitch,support in [(.2,1),(.2,2),(.12,1.5),(.35,1.5)]:
            for method,w in plans:
                params=method,w,pitch,support
                key=case+'-'+str(params)
                if key in done:continue
                if time.time()>=args.stop_at:return
                if spec:
                    if reference is None:
                        path=io.BytesIO()
                        reference=simulated(path,*spec)
                else:path=find(case)
                info=trial(args.engine.resolve(),path,params,reference)
                row=dict(case=case,key=key,settings=params,**info)
                with args.report.open('a',encoding='utf8') as f:print(json.dumps(row),file=f)
                if 'error' in row and 'Insufficient' not in row['error']:raise RuntimeError(row['error'])
                time.sleep(max(0,args.pause))
        if spec and reference is not None:path.close()
        print(case,flush=True)


if __name__=='__main__':run()
