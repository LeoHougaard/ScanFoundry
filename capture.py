# SPDX-License-Identifier: AGPL-3.0-or-later
"""Live, bounded stereo capture and export. No vendor process or SDK."""
from fusion import OUTPUT, RESERVE, GPU, grid, integrate, surface, save
from laser import Decoder, Stripes, Tracker, markers, apply, cv2, Q
from session_control import controlled
import numpy as np
from pathlib import Path
import datetime
import subprocess
import queue
import shutil
import threading
import struct
import json
import time

HERE=Path(__file__).resolve().parent
DIRECT=OUTPUT/'Laser'
PRESETS=('Parallel 11', 'Parallel 11 alternate')


def put_latest(q,item):
    try:q.put_nowait(item)
    except queue.Full:
        try:q.get_nowait()
        except queue.Empty:pass
        q.put_nowait(item)


def packets(stop,preset,stats):
    """Drain the USB pipe independently of image processing to limit display lag."""
    cmd=[str(HERE/'inspire-mf.exe'),'--live-alt' if preset==PRESETS[1] else '--live']
    q=queue.Queue(2)
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                          creationflags=subprocess.CREATE_NO_WINDOW)
    def drain():
        try:
            while header:=proc.stdout.read(4):
                n=struct.unpack('<I',header)[0]
                if not 100<n<6000000:raise ValueError("Unexpected JPEG packet size.")
                data=proc.stdout.read(n)
                if len(data)!=n:raise OSError("Incomplete stereo image.")
                stats['received']+=1
                if stats['received']>10:put_latest(q,data)
        except Exception as exc:
            put_latest(q,exc)
        finally:
            put_latest(q,None)
    reader=threading.Thread(target=drain,daemon=True)
    reader.start()
    try:
        last=time.monotonic()
        while not stop.is_set():
            try:packet=q.get(timeout=.2)
            except queue.Empty:
                if time.monotonic()-last>18:raise TimeoutError("No frames. Check USB and close other scanner programs.")
                continue
            if isinstance(packet,Exception):raise packet
            if packet is None:break
            last=time.monotonic()
            yield packet
    finally:
        if proc.poll() is None:
            try:proc.stdin.write(b'q');proc.stdin.flush()
            except OSError:pass
        try:proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise TimeoutError("Camera unresponsive. Unplug the scanner to reset it.")
        finally:
            reader.join(timeout=2)
            proc.stdout.close()
            proc.stdin.close()
        msg=proc.stderr.read().decode(errors='replace').strip()
        proc.stderr.close()
        if proc.returncode:raise RuntimeError(msg.splitlines()[-1] if msg else 'Scanner stopped unexpectedly.')


class Session:
    def __init__(self,preset=PRESETS[0],near=200,far=400):
        if not 200<=near<far<=400:raise ValueError('Choose a depth range within 200 to 400 mm.')
        self.preset=preset
        self.near=near
        self.far=far
        self.stop=threading.Event()
        self.record=threading.Event()
        self.frames=[]
        self.stats=dict(preset=preset,near_mm=near,far_mm=far,received=0,processed=0,
                        rejected=0,samples=0,accepted=0)
        self.tracker=Tracker()
        self.preview=queue.Queue(1)
        self.status="Connecting to the scanner..."
        self.rms=[]
        self.roi=None

    def run(self,seconds=180):
        with controlled(self) as progress,GPU() as gpu:
            gpu.setup('laser.cl')
            self.stats['gpu']=gpu.name
            decoder=Decoder()
            stripes=Stripes(gpu)
            stream=packets(self.stop,self.preset,self.stats)
            start=None
            try:
                for data in stream:
                    if start is None:start=time.monotonic()
                    left,right=decoder.pair(data)
                    dots=markers(left,right)
                    xyz,hits=stripes.extract(left,right)
                    mask=(xyz[:,2]>=self.near)&(xyz[:,2]<=self.far)
                    box=self.roi
                    if box:
                        x0,y0,x1,y1=box
                        mask &= (hits[:,0]>=2*x0)&(hits[:,0]<2*x1)&(hits[:,2]>=2*y0)&(hits[:,2]<2*y1)
                    xyz,hits=xyz[mask],hits[mask]
                    self.stats['processed']+=1
                    count=len(dots)
                    locked=False
                    if self.record.is_set():
                        pose=self.tracker.update(dots)
                        locked=pose is not None and len(xyz)>=40
                        if locked:
                            self.frames.append((xyz,pose.astype('f4')))
                            self.stats['accepted']+=1
                            self.stats['samples']+=len(xyz)
                            self.rms.append(self.tracker.rms)
                            if self.stats['samples']>=8_000_000:self.stop.set()
                        else:self.stats['rejected']+=1
                    progress(count,len(xyz),len(np.unique(hits[:,3])),locked)
                    if time.monotonic()-start>=seconds:self.stop.set()
                    # Overlay calibrated hits on the actual left camera view.
                    if self.stats['processed']%2==1:
                        img=cv2.resize(left,(640,512),interpolation=cv2.INTER_AREA)
                        img=cv2.cvtColor(cv2.convertScaleAbs(img,alpha=2.6,beta=-24),cv2.COLOR_GRAY2RGB)
                        img[(hits[:,2]/2).astype(int),(hits[:,0]/2).astype(int)]=(63,255,187)
                        for x,y,z in dots:
                            u=int((Q[2,3]*x/z-Q[0,3])/2)
                            v=int((Q[2,3]*y/z-Q[1,3])/2)
                            cv2.circle(img,(u,v),10,(255,189,65),1,cv2.LINE_AA)
                        put_latest(self.preview,(img,count,len(xyz),len(np.unique(hits[:,3])),locked))
            finally:
                stream.close()
                if start is not None:
                    self.stats['stream_seconds']=round(time.monotonic()-start,3)

    def export(self):
        if not self.frames:raise ValueError('No accepted frames. Keep at least five markers visible.')
        DIRECT.mkdir(exist_ok=True,parents=True)
        if shutil.disk_usage(DIRECT).free<RESERVE+32*self.stats['samples']+10_000_000:
            raise ValueError("Not enough space to preserve 100 GB free.")
        name=datetime.datetime.now().strftime('Laser_%Y%m%d_%H%M%S_%f')
        path=DIRECT/(name+'.npz')
        lengths=np.array([len(a) for a,_ in self.frames],dtype='i4')
        poses=np.stack([p for _,p in self.frames])
        self.stats['median_marker_fit_mm']=float(np.median(self.rms))
        self.stats['markers_in_map']=len(self.tracker.world)
        np.savez(path,xyz=np.concatenate([a for a,_ in self.frames]),lengths=lengths,
                 poses=poses,markers=self.tracker.world)
        path.with_suffix('.json').write_text(json.dumps(self.stats,indent=2))
        with path.with_suffix('.ply').open('xb') as f:
            f.write(('ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 laser mm\nelement vertex '+
                     str(int(lengths.sum()))+'\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode())
            for a,p in self.frames:
                f.write(apply(a,p).astype('<f4').tobytes())
        return path


def build(path,pitch=.25,support=2,largest=False,smooth=False,cut=False):
    with np.load(path,allow_pickle=False) as src:
        pts=src['xyz']
        poses=src['poses']
        offsets=np.r_[0,np.cumsum(src['lengths'])]
        targets=src['markers']
    if cut:
        center=targets.mean(0)
        normal=np.linalg.svd(targets-center,full_matrices=False)[2][-1]
        if center@normal>0:normal=-normal
        if np.percentile(abs((targets-center)@normal),95)>.6:
            raise ValueError("The markers are not coplanar. Turn off table removal.")
    def frames():
        for i,p in enumerate(poses):
            a=pts[offsets[i]:offsets[i+1]]
            if cut:a=a[(apply(a,p)-center)@normal>1.]
            if len(a):yield a,p
    bounds=[]
    for a,p in frames():
        cloud=apply(a,p)
        bounds.extend((cloud.min(0),cloud.max(0)))
    if not bounds:raise ValueError("No samples above the marker table.")
    region=grid(np.array(bounds),pitch,False)
    with GPU() as gpu:
        gpu.setup()
        a,n,total=integrate(gpu,frames(),region,support,lambda _:None)
    mesh=surface(a,region,largest,smooth)
    report=dict(project=path.stem,frames=n,samples=total,triangles=mesh.GetNumberOfPolys(),
                spacing_mm=region[2],support=support,cut=cut,smooth=smooth,largest=largest)
    return save(mesh,report),report
