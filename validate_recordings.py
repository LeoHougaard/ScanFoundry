# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare surfaces to withheld batches of laser points, using a common marker track."""
import argparse
import ctypes
import io
import json
import struct
import subprocess
import time
from pathlib import Path
from offline_validation import DIRECT, cv2, np
from native_engine import ENGINE


def read_views(path,exe):
    result=subprocess.run([exe,'retrack',path,'--poses'],capture_output=True,
                          creationflags=subprocess.CREATE_NO_WINDOW,timeout=60)
    report=json.loads(result.stdout)
    if not report['ok']:raise RuntimeError(report['error'])
    trajectory=np.array(report['trajectory'])
    positions={row[0]:row[1:] for row in trajectory}
    markers=np.asarray(report['markers'],dtype='<f8')
    frames=[];t=[];pose=[];err=[]
    with path.open('rb') as f:
        if f.read(4)!=b'IFV1':raise ValueError('Expected IFV1')
        while header:=f.read(16):
            seconds,n,count=struct.unpack('<dII',header)
            f.seek(n*24,1)
            xyz=np.frombuffer(f.read(12*count),'<f4').reshape(-1,3)
            if seconds not in positions:continue
            row=positions[seconds]
            frames.append(xyz);t.append(seconds);pose.append(row[1:].reshape(3,4));err.append(row[0])
    if len(frames)!=len(trajectory):raise ValueError('Frame mismatch')
    return markers,np.array(t),np.array(pose),np.array(err),frames


def split(data,period,fold,bidirectional=False,journal=None,camera=None):
    m,t,pose,err,frames=data
    center=m.mean(0)
    normal=np.linalg.svd(m-center,full_matrices=False)[2][-1]
    if normal@center>0:normal=-normal
    if np.std((m-center)@normal)>.4:raise ValueError('No reliable plate')
    train=(np.floor((t-t[0])/period).astype(int)%2)==fold
    archive=io.BytesIO()
    selected=[f for f,keep in zip(frames,train) if keep]
    extra={}
    if journal is not None:
        # Don't let the marker refit see a held-out view. The original map
        # and initial poses still come from the full recorded trajectory.
        stamps,obs=journal
        if len(stamps)!=len(train):raise ValueError('Frame timestamp count mismatch')
        extra=dict(frame_times=stamps[train].astype('<f8'),marker_model=np.array([1],'<i4'),
                   observations=obs[np.isin(obs[:,0],stamps[train])].astype('<f8'))
    if camera is not None:
        extra["rectified_camera"]=camera
    np.savez(archive,markers=m,poses=pose[train].astype('<f4'),errors=err[train].astype('<f8'),
             lengths=np.array(list(map(len,selected)),'<i4'),xyz=np.concatenate(selected),**extra)
    test=[]
    for i in np.flatnonzero(~train):
        q=frames[i]@pose[i,:,:3].T+pose[i,:,3]
        h=(q-center)@normal
        radius=np.linalg.norm(q-center-h[:,None]*normal,axis=1)
        test.append(q[(h>=2)&(h<95)&(radius<63)])
    q=np.concatenate(test)
    # Same spatial sampling for every estimator. Sampling one observation
    # per cell limits the influence of a bright, frequently hit stripe.
    indices=np.floor(q/.3).astype(np.int64)
    keys=indices@np.array([1,65536,65536**2],np.int64)
    _,ids=np.unique(keys,return_index=True)
    rng=np.random.default_rng(107)
    ref=q[rng.choice(ids,min(16000,len(ids)),replace=False)]
    if len(ref)<500:raise ValueError('Insufficient withheld points')
    if bidirectional:
        # Use all held-out samples for the reverse distance. Limiting the
        # number of points here would penalize larger surface areas.
        return archive.getvalue(),(ref.astype('<f4'),ReverseCheck(q,center,normal))
    return archive.getvalue(),ref.astype('<f4')


class ReverseCheck:
    def __init__(self,points,center,normal):
        self.points=np.ascontiguousarray(points,np.float32)
        self.tree=cv2.flann_Index(self.points,dict(algorithm=4,leaf_max_size=12))
        self.center=center
        self.normal=normal

    def measure(self,tri,areas):
        # Select points uniformly by physical area, so tessellation density
        # and triangle aspect ratio cannot drive the result.
        rng=np.random.default_rng(415)
        mass=areas.astype(np.float64)
        a,b,c=tri[rng.choice(len(tri),24000,p=mass/mass.sum())].transpose(1,0,2)
        s,t=rng.uniform(size=(2,len(a),1))
        s=np.sqrt(s)
        q=(1-s)*a+s*((1-t)*b+t*c)
        h=(q-self.center)@self.normal
        radius=np.linalg.norm(q-self.center-h[:,None]*self.normal,axis=1)
        q=q[(h>=2)&(h<95)&(radius<63)]
        if len(q)<100:raise ValueError('Insufficient surface inside the test crop')
        _,sq=self.tree.knnSearch(np.ascontiguousarray(q,np.float32),1,params=dict(checks=-1))
        return dict(reverse_025=float(np.mean(sq<=.25**2)),reverse_04=float(np.mean(sq<=.4**2)),
                    reverse_p90_mm=float(np.percentile(np.sqrt(sq),90)))


def near_surface(ref,tri):
    # Nearest triangles by centroid are candidates, then use the distance
    # to the triangle interior, edges or corners. Avoid vertex-spacing bias.
    centers=np.ascontiguousarray(tri.mean(axis=1),np.float32)
    tree=cv2.flann_Index(centers,dict(algorithm=4,leaf_max_size=12))
    idx,_=tree.knnSearch(ref,min(12,len(centers)),params=dict(checks=-1))
    a,b,c=tri[idx].transpose(2,0,1,3)
    q=ref[:,None,:]
    dot=lambda x,y:np.einsum('...i,...i->...',x,y)
    def edge(x,y):
        d=y-x
        k=np.clip(dot(q-x,d)/np.maximum(dot(d,d),1e-18),0,1)
        r=q-x-k[:,:,None]*d
        return dot(r,r)
    normal=np.cross(b-a,c-a)
    length2=dot(normal,normal)
    inside=length2>1e-16
    for x,y in [(a,b),(b,c),(c,a)]:inside&=dot(np.cross(y-x,q-x),normal)>=0
    plane=dot(q-a,normal)**2/np.maximum(length2,1e-16)
    dist=np.where(inside,plane,np.minimum(edge(a,b),np.minimum(edge(b,c),edge(c,a))))
    return np.sqrt(dist.min(axis=1))


def run_trial(exe,params,archive,ref):
    method,w,pitch,support=params
    options=['--cut','--estimator',method,'--confidence',str(w),
             '--pitch',str(pitch),'--support',str(support)]
    return mesh_trial(exe,options,archive,ref)


def mesh_trial(exe,options,archive,ref):
    args=[exe,'study','-',*options]
    r=subprocess.run(args,input=archive,capture_output=True,
                     creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS,timeout=90)
    header,_,data=r.stdout.partition(b'\n')
    info=json.loads(header)
    if not info['ok']:return dict(error=info['error'])
    n=int.from_bytes(data[:4],'little')
    vertices=np.frombuffer(data,'<f4',3*n,4).reshape(-1,3)
    ids=np.frombuffer(data,'<i4',offset=4+12*n).reshape(-1,3)
    if len(ids)!=info['triangles']:raise ValueError('Triangle count mismatch')
    tri=vertices[ids]
    areas=.5*np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
    metrics={}
    if isinstance(ref,tuple):
        ref,reverse=ref
        metrics=reverse.measure(tri,areas)
    dist=near_surface(ref,tri)
    area=areas.sum()
    return dict(n=len(ref),alignment=info.get('frame_fit',{}).get('method','recorded'),
                median_mm=float(np.median(dist)),p90_mm=float(np.percentile(dist,90)),
                within_025=float(np.mean(dist<=.25)),within_04=float(np.mean(dist<=.4)),
                area_mm2=float(area),**metrics,**{k:info[k] for k in ['spacing_mm','triangles','components',
                'largest_percent','boundary_edges','nonmanifold_edges']})


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--report',type=Path,required=True)
    cli.add_argument('--stop-at',type=float,required=True)
    cli.add_argument('--pause',type=float,default=2)
    cli.add_argument('files',nargs='+',type=Path)
    args=cli.parse_args()
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(),0x40)
    done=set()
    if args.report.exists():
        for line in args.report.read_text().splitlines():done.add(json.loads(line)['key'])
    for p in args.files:
        if time.time()>=args.stop_at:break
        data=read_views(p,args.engine.resolve())
        for period in [.45,1.2,2.4]:
            for fold in [0,1]:
                try:archive,ref=split(data,period,fold)
                except ValueError as exc:
                    print(p.name,str(exc),flush=True);break
                for pitch,support in [(.2,1),(.2,2),(.12,1.5),(.35,1.5)]:
                    for method in ['standard','robust','incidence']:
                        for w in [0,.5]:
                            params=method,w,pitch,support
                            key=str((p.stem,period,fold,params))
                            if key in done:continue
                            if time.time()>=args.stop_at:return
                            stats=run_trial(args.engine.resolve(),params,archive,ref)
                            r=dict(key=key,source=p.stem,period=period,fold=fold,settings=params,**stats)
                            with args.report.open('a',encoding='utf8') as f:print(json.dumps(r),file=f)
                            time.sleep(max(args.pause,0))
            print(p.name,period,flush=True)


if __name__=='__main__':main()
