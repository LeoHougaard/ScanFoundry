# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare stereo with ray-plane triangulation on saved turntable observations."""
import argparse
import json
import os
from pathlib import Path
os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"
import numpy as np
from inspire import HERE
from laser import LINES,Q,cv2
from validate_recordings import read_views


def affine(x,y,width):
    # Robust graph plane with decreasing residual width. Inputs are
    # coordinates, never the nominal size of a part.
    a=np.column_stack((x,np.ones(len(x))))
    b=np.array([0.,0.,np.median(y)])
    for i in range(8):
        e=(y-a@b)/max(width,.45*.72**i)
        w=1./(1.+e*e)**2
        b=np.linalg.solve(a.T@(w[:,None]*a),a.T@(y*w))
    return b


def stripe_ids(p):
    # Old archives did not store the stripe number. Invert the rectified
    # coordinates and recover the original stereo match gate.
    l=p[:,0]/p[:,2]*Q[2,3]-Q[0,3]
    y=p[:,1]/p[:,2]*Q[2,3]-Q[1,3]
    r=l-(Q[2,3]/p[:,2]-Q[3,3])/Q[3,2]
    band=np.floor(np.round(y)*5/1024).astype(int).clip(0,4)
    ids=np.full(len(p),-1)
    residual=np.full(len(p),np.inf)
    for k in range(11):
        a,b,c,d,e,f=LINES[k,band].T
        q=r-((a*l+b*y+d)*l+(c*y+e)*y+f)+1.3
        use=abs(q)<abs(residual)
        ids[use]=k
        residual[use]=q[use]
    return ids,residual


def read_case(path,engine):
    if path.name.endswith('_views.bin'):
        m,_,poses,err,frames=read_views(path,engine)
    else:
        with np.load(path,allow_pickle=False) as f:
            m=f['markers']
            poses=f['poses'].astype(float)
            frames=np.split(f['xyz'],np.cumsum(f['lengths'])[:-1])
            err=f['errors'] if 'errors' in f else np.zeros(len(poses))
    center=m.mean(0)
    n=np.linalg.svd(m-center,full_matrices=False)[2][-1]
    if n[2]>0:n=-n
    if np.std((m-center)@n)>.5:raise ValueError('The markers are not on a flat plate.')
    x=np.cross([0,1,0],n)
    if np.linalg.norm(x)<.01:raise ValueError('Unsuitable marker orientation.')
    x/=np.linalg.norm(x)
    axes=np.stack([x,np.cross(n,x),n],axis=1)
    clear=np.ones((721,721),np.uint8)
    for dot in (m-center)@axes:
        u,v=np.rint(dot[:2]*4+360).astype(np.int32)
        cv2.circle(clear,(u,v),25,0,-1)
    camera=poses[:,:,:3].transpose(0,2,1)@axes
    offsets=(poses[:,:,3]-center)@axes
    # Select a band about the marker plane, excluding 6.25 mm around
    # each marker. This crop is defined by the archived stereo points.
    samples=[];local=[];ids=[]
    for i,p in enumerate(frames):
        if err[i]>.42:continue
        q=p@camera[i]+offsets[i]
        use=(q[:,2]>-1.45)&(q[:,2]<.75)&((q[:,:2]**2).sum(1)<72**2)
        xy=np.rint(q[use,:2]*4+360).astype('i4')
        keep=clear[xy[:,1],xy[:,0]]>0
        local.append(q[use][keep]);samples.append(p[use][keep])
        ids.append(np.full(int(keep.sum()),i))
    if not samples:raise ValueError('No supported observations.')
    q=np.concatenate(local);p=np.concatenate(samples);ids=np.concatenate(ids)
    labels,res=stripe_ids(p)
    fit=(ids%2)==0
    if fit.sum()<1200:raise ValueError('Too few points on the even frames.')
    coeff=affine(q[fit,:2],q[fit,2],.13)
    residual=q[:,2]-q[:,:2]@coeff[:2]-coeff[2]
    valid=(~fit)&(abs(res)<=1.35)&(labels>=0)
    if valid.sum()<1500 or np.median(abs(residual[fit]))>.30:
        raise ValueError('Sparse or inconsistent support surface.')
    # Use the fitted plane normal for the derivative of this same signed
    # residual when changing the camera-frame coordinates.
    p=p[valid].astype(float)
    normals=camera[ids[valid]]@np.r_[-coeff[:2],1.]
    h=residual[valid]
    den=np.sum(p*normals,axis=1)
    if np.min(abs(den))<20:raise ValueError('Rays nearly parallel to the support.')
    return dict(name=path.stem,points=p,ids=labels[valid],normal=normals,err=h,
                projected=p*(1-h/den)[:,None],scale=np.linalg.norm(np.r_[coeff[:2],1.]),
                edge=res[valid])


def train(cases,line,key):
    rng=np.random.default_rng(418)
    sites=[]
    for row in cases:
        a=row[key][row['ids']==line]
        if len(a)<100:continue
        sites.append(a[rng.choice(len(a),min(len(a),3000),replace=False)])
    if len(sites)<3:return
    xyz=np.concatenate(sites)
    if np.std(xyz[:,2])<10:return
    coef=affine(xyz[:,1:],xyz[:,0],.075)
    normal=np.r_[1.,-coef[:2]]
    scale=np.linalg.norm(normal)
    return normal/scale,coef[2]/scale


def run_plane(records,idx,key):
    row=records[idx]
    other=records[:idx]+records[idx+1:]
    methods=['stereo','left_only','right_only','symmetric']
    values={k:[] for k in methods}
    edges=[];sheet=[]
    for line in range(11):
        fit=train(other,line,key)
        if not fit:continue
        direction,offset=fit
        flag=row['ids']==line
        if flag.sum()<200:continue
        p=row['points'][flag];e=row['err'][flag];n=row['normal'][flag]
        off=p@direction-offset
        ray=p-np.array([1./Q[3,2],0.,0.])
        if min(np.min(abs(p@direction)),np.min(abs(ray@direction)))<1.:continue
        left=p*(-off/(p@direction))[:,None]
        right=ray*(-off/(ray@direction))[:,None]
        values['stereo'].append(e/row['scale'])
        for kind,dp in [('left_only',left),('right_only',right),('symmetric',.5*(left+right))]:
            values[kind].append((e+np.sum(dp*n,axis=1))/row['scale'])
        edges.append(row['edge'][flag]);sheet.append(off)
    if not sheet:return
    def stat(x):
        a=np.abs(np.concatenate(x))
        return dict(n=len(a),median=round(float(np.median(a)),6),p95=round(float(np.percentile(a,95)),6))
    return dict(source=row['name'],lines=len(sheet),locus_px=stat(edges),plane_distance_mm=stat(sheet),
                support_residual_mm={k:stat(v) for k,v in values.items()})


def benchmark(engine,files):
    cv2.setNumThreads(1)
    sources=[];skipped=[]
    if len(set(f.resolve() for f in files))!=len(files):raise ValueError('Duplicate recording.')
    stems=set()
    for f in files:
        base=f.stem.removesuffix('_views')
        if base in stems:raise ValueError('Use the archive or its view journal only once.')
        stems.add(base)
        meta=f.with_name(base+'.json')
        if meta.is_file() and json.loads(meta.read_text()).get('profile','factory')!='factory':
            skipped.append(dict(source=f.stem,reason='Requires factory rays.'))
            continue
        try:sources.append(read_case(f,engine))
        except (ValueError,np.linalg.LinAlgError) as ex:
            skipped.append(dict(source=f.stem,reason=str(ex)))
    if len(sources)<4:raise ValueError('Need at least four distinct usable factory recordings.')
    result=dict(excluded=skipped,interpretation='Turntable agreement only. The region and stripe labels '
        'use the original stereo observations. Even frames fit the support and odd frames test it. '
        'Each laser fit excludes the entire recording under test.')
    for key in ['projected','points']:
        rows=[run_plane(sources,i,key) for i in range(len(sources))]
        use=[r for r in rows if r]
        if not use:raise ValueError('No lines with sufficient overlap across recordings.')
        means={k:round(float(np.median([r['support_residual_mm'][k]['median'] for r in use])),6)
               for k in use[0]['support_residual_mm']}
        result[key]=dict(usable=len(use),n=sum(r['support_residual_mm']['stereo']['n'] for r in use),
                         medians_mm=means,records=use)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',nargs='+',type=Path)
    parser.add_argument('--engine',type=Path,default=HERE/'InspireFusion.exe')
    args=parser.parse_args()
    print(json.dumps(benchmark(args.engine,args.files),indent=2))
