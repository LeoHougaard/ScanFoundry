# SPDX-License-Identifier: AGPL-3.0-or-later
"""Repeatable checks of block measurement, independent of scanner calibration."""
from io import BytesIO
import json
import subprocess
import numpy as np


def drilled(seed=0,*,floor=True,one_sided=False,rim_ratio=12,omit=None,taper=0,
            floor_height=None,flat_density=None):
    """Five exposed faces, oversampled countersinks and a raised marker ring.

    This stresses fitting only. These synthetic samples are not a camera model.
    No target dimensions, angles or support heights are shared with the fitter.
    """
    rng=np.random.default_rng(seed)
    size=rng.uniform([55,19,28],[76,30,53])
    half=size*.5
    base=rng.uniform(-.54,-.12) if floor_height is None else floor_height
    density=flat_density or rng.uniform(3.,11.)
    parts=[]
    for axis,sign in [(0,-1),(0,1),(1,-1),(1,1),(2,1)]:
        if omit==(axis,sign):continue
        a,b=[k for k in range(3) if k!=axis]
        span=size[[a,b]]
        count=np.maximum(1,np.floor(span/rng.uniform(12,16)).astype(int))
        step=span/count
        radius=rng.uniform(.235,.30)*min(step)
        bevel=rng.uniform(.5,1.15)
        pts=rng.uniform(-.5,.5,(int(np.prod(span)*density),2))*(span-1.2)
        d=np.linalg.norm((pts+span/2)%step-step/2,axis=1)
        pts=pts[d>radius+bevel]
        v=np.insert(pts,axis,sign*half[axis],axis=1)
        parts.append(v)
        for i in range(count[0]):
            for j in range(count[1]):
                center=(np.array([i,j])+.5)*step-span/2
                n=int(2*np.pi*radius*bevel*density*rim_ratio)
                phase=rng.uniform(-np.pi,np.pi,n)
                depth=rng.uniform(.02,bevel*1.4,n)
                xy=center+np.c_[np.cos(phase),np.sin(phase)]*(radius+np.maximum(0,bevel-depth))[:,None]
                parts.append(np.insert(xy,axis,sign*(half[axis]-depth),axis=1))
    part=np.concatenate(parts)
    if taper:part[:,0]*=1+taper*part[:,2]/half[0]
    part[:,2]+=half[2]+base
    angle=rng.uniform(0,2*np.pi)
    c,s=np.cos(angle),np.sin(angle)
    rot=np.array([[c,-s],[s,c]])
    part[:,:2]=part[:,:2]@rot+rng.uniform(-3,3,2)
    pieces=[part+rng.normal(0,rng.uniform(.035,.115),part.shape)]
    if floor:
        p=rng.uniform(-54,54,(46000,2))
        keep=(np.linalg.norm(p,axis=1)<54)&(np.max(abs(p@rot.T)-half[:2],axis=1)>3)
        if one_sided:keep&=p[:,0]>22
        p=p[keep]
        pieces.append(np.c_[p,base+rng.normal(0,.075,len(p))])
    # Marker discs are visible even if the rest of the table is dark.
    theta=np.arange(12)*np.pi/6.
    dots=np.c_[49*np.cos(theta),49*np.sin(theta),np.zeros(12)]
    for d in dots:
        uv=rng.uniform(-3,3,(900,2))
        uv=uv[np.linalg.norm(uv,axis=1)<3]
        pieces.append(d+np.c_[uv,rng.normal(0,.065,len(uv))])
    pieces.append(rng.uniform([-46,-46,-1],[46,46,size[2]+2],(1800,3)))
    points=np.concatenate(pieces)
    rng.shuffle(points)
    transform=lambda p:p*np.array([-1,1,-1])+[0,0,310]
    path=BytesIO()
    np.savez(path,xyz=transform(points).astype('<f4'),
             markers=transform(dots).astype('<f8'),
             poses=np.eye(3,4,dtype='<f4')[None],lengths=np.array([len(points)],'<i4'))
    path.seek(0)
    return path,np.sort(size),base


def native_measure(exe,path,*args):
    r=subprocess.run([exe,'block','-',*args],input=path.getvalue(),capture_output=True,timeout=60,
                     creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS|subprocess.CREATE_NO_WINDOW)
    report=json.loads(r.stdout)
    if r.returncode or not report.get('ok'):raise ValueError(report.get('error','Native measurement failed'))
    return report


def compare(seed,engine=None):
    from block import measure
    path,true,base=drilled(seed)
    # Deliberately mismatched references exercise separation of fit and comparison.
    out=dict(seed=seed,truth_mm=np.round(true,5).tolist(),support_z_mm=round(base,5))
    for method in (['legacy','faces','native'] if engine else ['legacy','faces']):
        report=(native_measure(engine,path,'--nominal','11','23','57') if method=='native'
                else measure(path,[11,23,57],method=method))
        sizes=[d['mm'] for d in report['dimensions']]
        error=np.round(np.asarray(sizes)-true,5).tolist() if len(sizes)==3 else None
        out[method]=dict(measured_mm=sizes,error_mm=error)
        if method=='native':
            out[method]['first_grid_mm']=[d['first_grid_mm'] for d in report['dimensions']]
            out[method]['grid_range_mm']=[d['grid_range_mm'] for d in report['dimensions']]
        if method!='legacy':out[method]['support']=report['support_plane']['usable']
    return out


def evaluate(start,count,engine=None):
    if count<1:raise ValueError('Expected at least one case.')
    rows=[compare(seed,engine) for seed in range(start,start+count)]
    metrics={}
    for method in (['legacy','faces','native'] if engine else ['legacy','faces']):
        errors=np.array([r[method]['error_mm'] for r in rows if r[method]['error_mm'] is not None])
        metrics[method]=dict(complete=len(errors),cases=count)
        if len(errors):
            metrics[method].update(mae_mm=round(float(abs(errors).mean()),5),
                p95_mm=round(float(np.percentile(abs(errors),95)),5),
                worst_mm=round(float(abs(errors).max()),5))
    return dict(synthetic=True,first_seed=start,summary=metrics,runs=rows)


if __name__=='__main__':
    import argparse
    from pathlib import Path
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first',type=int,default=1000)
    parser.add_argument('--count',type=int,default=100)
    parser.add_argument('--engine',type=Path,help='Also exercise the compiled block fitter.')
    args=parser.parse_args()
    print(json.dumps(evaluate(args.first,args.count,args.engine),separators=(',',':')))
