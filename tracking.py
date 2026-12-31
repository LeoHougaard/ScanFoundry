# SPDX-License-Identifier: AGPL-3.0-or-later
"""Geometric frame registration for small motions in a 640 x 512 depth stream."""
import numpy as np


def directions(intrinsics):
    fx,fy,cx,cy=intrinsics
    y,x=np.mgrid[:512,:640].astype('f4')
    return np.stack(((x-cx)/fx,(y-cy)/fy,np.ones_like(x)),axis=2)


def transform(twist, center):
    a,b,c=twist[:3]
    skew=np.array([[0,-c,b],[c,0,-a],[-b,a,0]])
    t=np.linalg.norm(twist[:3])
    rotation=np.eye(3)+np.sinc(t/np.pi)*skew+.5*np.sinc(t/(2*np.pi))**2*(skew@skew)
    result=np.eye(4)
    result[:3,:3]=rotation
    result[:3,3]=twist[3:]+center-rotation@center
    return result


def align(reference, moving, rays, intrinsics, guess=None):
    """Point-to-plane ICP. Return current-to-reference pose or reject a weak fit."""
    fx,fy,cx,cy=intrinsics
    pose=np.eye(4) if guess is None else guess.copy()
    origin=np.array([0.,0.,300.])
    for stride,limit,radius,steps in [(5,6.,4,7),(3,2.,2,5)]:
        sub=moving[::stride,::stride]
        rows,cols=np.nonzero(sub)
        if len(rows)<70:
            raise ValueError("Too little depth for tracking.")
        if len(rows)>5000:
            take=np.linspace(0,len(rows)-1,5000).astype(int)
            rows,cols=rows[take],cols[take]
        src=rays[rows*stride,cols*stride]*sub[rows,cols,None]
        for _ in range(steps):
            pt=src@pose[:3,:3].T+pose[:3,3]
            x,y,z=pt.T
            u=np.rint(x*fx/z+cx).astype(int)
            v=np.rint(y*fy/z+cy).astype(int)
            ok=(u>=radius)&(v>=radius)&(u<640-radius)&(v<512-radius)
            u,v,pt=u[ok],v[ok],pt[ok]
            d=reference[v,u]
            ok=np.abs(d-pt[:,2])<limit
            u,v,pt,d=u[ok],v[ok],pt[ok],d[ok]
            dst=rays[v,u]*d[:,None]
            def neighbor(x,y):
                val=reference[y,x]
                return rays[y,x]*val[:,None], np.abs(val-d)<radius*1.8
            l,lo=neighbor(u-radius,v)
            r,ro=neighbor(u+radius,v)
            t,to=neighbor(u,v-radius)
            b,bo=neighbor(u,v+radius)
            ok=lo&ro&to&bo
            pt,dst=pt[ok],dst[ok]
            if len(pt)<max(60,len(src)*.12):
                raise ValueError("Tracking lost. Move more slowly or include more detail.")
            normals=np.cross((r-l)[ok],(b-t)[ok])
            normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-6)
            residual=((dst-pt)*normals).sum(1)
            weight=1/np.sqrt(1+(residual/(limit*.18))**2)
            jac=np.column_stack((np.cross(pt-origin,normals),normals))*weight[:,None]
            delta,_,rank,s=np.linalg.lstsq(jac,residual*weight,rcond=1e-6)
            if rank<6 or s[-1]/s[0]<.00008:
                raise ValueError("Ambiguous surface. Include more non-flat features.")
            pose=transform(delta,origin)@pose
            if np.linalg.norm(delta[3:])<.005 and np.linalg.norm(delta[:3])<.0001:
                break
    err=float(np.median(np.abs(residual)))
    if err>.55 or np.linalg.norm(pose[:3,:3]@origin+pose[:3,3]-origin)>14 or np.trace(pose[:3,:3])<2.97:
        raise ValueError("Motion or alignment error too large.")
    return pose,err
