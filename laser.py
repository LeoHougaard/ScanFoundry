# SPDX-License-Identifier: AGPL-3.0-or-later
"""INSPIRE 2 stereo line reconstruction and rigid marker tracking."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
import json
import numpy as np
from opencv_support import cv2

CAL=json.loads(Path(__file__).with_name('calibration.json').read_text())
Q=np.array(CAL['Q'])
LINES=np.array(CAL['lines'],dtype='f4')[:,:,2:]
W,H=1280,1024


def mapping(side):
    c=np.array(CAL[side])
    cx,cy,fx,fy=c[:4]
    mat=np.array([[fx,0,cx],[0,fy,cy],[0,0,1]])
    return cv2.initUndistortRectifyMap(mat,c[4:9],np.eye(3),
        np.linalg.inv(c[-9:].reshape(3,3)),(W,H),cv2.CV_16SC2)


def triangulate(l,r,y):
    z=Q[2,3]/(Q[3,2]*(l-r)+Q[3,3])
    return np.column_stack(((l+Q[0,3])*z/Q[2,3],(y+Q[1,3])*z/Q[2,3],z)).astype('f4')


def dots(img):
    binary=cv2.threshold(img,29,255,cv2.THRESH_BINARY)[1]
    opened=cv2.morphologyEx(binary,cv2.MORPH_OPEN,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(9,5)))
    circles=[]
    for contour in cv2.findContours(opened,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0]:
        if len(contour)<28 or not 100<cv2.contourArea(contour)<2400: continue
        (x,y),(w,h),_=cv2.fitEllipse(contour)
        if 14<h<58 and w/h>.29 and .70<cv2.contourArea(contour)/(.7854*w*h)<1.22 and y>h*.36 and y<H-h*.36:
            circles.append((x,y,h))
    return np.array(circles).reshape(-1,3)


def markers(left,right):
    a,b=dots(left),dots(right)
    if not len(a) or not len(b):return np.empty((0,3))
    i,j=np.where(abs(a[:,None,1]-b[:,1])<1.6)
    pts=triangulate(a[i,0],b[j,0],a[i,1])
    size=(a[i,2]+b[j,2])*.5*pts[:,2]/Q[2,3]
    ok=(pts[:,2]>=195)&(pts[:,2]<=405)&(size>4.8)&(size<7.4)&(abs(a[i,2]-b[j,2])<6.)
    i,j,pts=i[ok],j[ok],pts[ok]
    return pts[(np.bincount(i)[i]==1)&(np.bincount(j)[j]==1)]


class Decoder:
    def __init__(self):
        self.maps=[mapping(k) for k in "LR"]

    def pair(self,packet):
        im=cv2.imdecode(np.frombuffer(packet,'u1'),cv2.IMREAD_GRAYSCALE)
        if im is None or im.shape!=(H*2,W):
            raise ValueError("Unexpected stereo frame.")
        return [cv2.remap(a,*m,cv2.INTER_LINEAR) for a,m in zip(im.reshape(2,H,W),self.maps)]

class Stripes:
    def __init__(self, gpu):
        import ctypes
        self.gpu=gpu
        self.centers=gpu.buffer(W*H*8)
        self.out=np.empty((2,H,W),'f4')
        self.threshold=ctypes.c_int(36)

    def extract(self,left,right):
        g=self.gpu
        gray=np.vstack([cv2.GaussianBlur(im,(5,5),1.) for im in (left,right)])
        # A dark pair cannot contain a ridge. Reset the reusable host
        # buffer explicitly even if the previous exposure was bright.
        if gray.max() < self.threshold.value:
            self.out.fill(0)
            return np.empty((0,3),'f4'),np.empty((0,4),'f4')
        # Rewriting one input buffer on the B580 sometimes returned ridges
        # from the preceding frame, even with blocking writes and clFinish.
        with g.upload(gray) as image:
            g.run('ridges',W*H*2,image,self.centers,self.threshold)
        g.transfer(self.centers,self.out,True)
        a,b=self.out
        y,x=np.nonzero(a>0)
        ry,rx=np.nonzero(b>0)
        # Pair ridges within each epipolar row, then gate by the calibrated line.
        counts=np.bincount(ry,minlength=H)[y]
        if counts.sum()>600000: raise ValueError("Too many highlights. Reduce exposure.")
        i=np.repeat(np.arange(len(y)),counts)
        j=np.searchsorted(ry,y)[i]+np.arange(len(i))-np.repeat(counts.cumsum()-counts,counts)
        l=a[y,x]
        r=b[ry,rx]
        disparity=l[i]-r[j]
        ok=(disparity>-142)&(disparity<292)
        i,j=i[ok],j[ok]
        y=y.astype('f4')
        features=np.stack([l*l,l*y,y*y,l,y,np.ones_like(l)],1)
        curves=LINES[:11,(y*5/H).astype(int)]
        # The 1.3 px offset centers a matching window. Depth uses measured disparity.
        pred=np.einsum('ijk,jk->ij',curves,features)-1.3
        err=np.abs(pred[:,i]-r[j])
        k=err.argmin(0)
        ok=err[k,np.arange(len(i))]<1.35
        i,j,k=i[ok],j[ok],k[ok]
        keep=(np.bincount(i)[i]==1)&(np.bincount(j)[j]==1)
        i,j,k=i[keep],j[keep],k[keep]
        hits=np.column_stack((l[i],r[j],y[i],k)).astype('f4')
        xyz=triangulate(l[i],r[j],y[i])
        n=len(hits)
        # Retain points on a continuous stripe, reject isolated coincidences.
        order=np.lexsort((hits[:,0],hits[:,2],hits[:,3]))
        hits=hits[order]
        xyz=xyz[order]
        keep=np.zeros(n,bool)
        for step in (1,2,3):
            diff=hits[step:]-hits[:-step]
            good=(diff[:,3]==0)&(diff[:,2]>0)&(diff[:,2]<=4)&(abs(diff[:,0])<6)&(abs(diff[:,1])<6)
            keep[:-step]|=good
            keep[step:]|=good
        keep &= (xyz[:,2]>=200)&(xyz[:,2]<=400)
        return xyz[keep],hits[keep]

def apply(points, pose):
    return points@pose[:3,:3].T+pose[:3,3]


def fit(source, target):
    a,b=source.mean(0),target.mean(0)
    u,s,v=np.linalg.svd((source-a).T@(target-b))
    if s[1]<30:raise ValueError("Markers too close or collinear.")
    r=v.T@u.T
    if np.linalg.det(r)<0:
        v[-1]*=-1
        r=v.T@u.T
    return np.column_stack((r,b-r@a))


def nearest(a,b,limit):
    d=np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2)
    j=d.argmin(1)
    i=np.where((d.min(1)<limit)&(d.argmin(0)[j]==np.arange(len(a))))[0]
    return i,j[i]


class Tracker:
    """Fit to an expanding map in the first frame's coordinates."""
    def __init__(self):
        self.world=None
        self.pose=np.eye(4)[:3]
        self.support=0
        self.rms=0.

    def update(self,pts):
        self.support=0
        if len(pts)<5:return None
        if self.world is None:
            first=np.linalg.norm(pts[:,None]-pts[None,:],axis=2)
            ok=((first<9).sum(1)==1)
            if ok.sum()<5:return None
            if np.linalg.svd(pts[ok]-pts[ok].mean(0),compute_uv=False)[1]<10:return None
            self.world=pts[ok].astype(float)
            self.support=len(self.world)
            return self.pose.copy()
        target=self.world
        src=apply(pts,self.pose)
        i,j=nearest(src,target,13)
        if len(i)<4:return None
        # Retain a mutually rigid subset, including when markers appear or disappear.
        dist=lambda a:np.linalg.norm(a[:,None]-a[None,:],axis=2)
        diff=abs(dist(pts[i])-dist(target[j]))
        keep=(diff<1.15).sum(1)>=max(4,len(i)*.55)
        if keep.sum()<4:return None
        try:
            pose=fit(pts[i[keep]],target[j[keep]])
            for gate in (1.25,.8):
                moved=apply(pts,pose)
                i,j=nearest(moved,target,gate)
                if len(i)<4:return None
                pose=fit(pts[i],target[j])
        except ValueError:
            return None
        moved=apply(pts,pose)
        rms=float(np.sqrt(np.mean(np.sum((moved[i]-target[j])**2,axis=1))))
        if rms>.43 or (len(i)==4 and rms>.25):return None
        self.rms=rms
        self.support=len(i)
        self.pose=pose
        # A new observation must repeat in two accepted views to join the map.
        fresh=moved[np.linalg.norm(moved[:,None]-target[None,:],axis=2).min(1)>8]
        if len(fresh) and len(getattr(self,'pending',[])) and len(target)<300:
            a,b=nearest(fresh,self.pending,.65)
            if len(a):
                self.world=np.vstack((target,(fresh[a]+self.pending[b])*.5))
        self.pending=fresh
        # Four matches can extend the map, but only save frames supported by five.
        return pose.copy() if len(i)>=5 else None
