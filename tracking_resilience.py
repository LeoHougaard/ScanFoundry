# SPDX-License-Identifier: AGPL-3.0-or-later
"""Offline sensitivity of a camera trajectory to marker loss and clutter."""
import argparse
import ctypes
import io
import json
from pathlib import Path
import struct
import subprocess
import time
from offline_validation import np
from native_engine import ENGINE


def read(path):
    with path.open('rb') as f:
        if f.read(4)!=b'IFV1':raise ValueError('Expected recorded views')
        while header:=f.read(16):
            t,n,k=struct.unpack('<dII',header)
            m=np.frombuffer(f.read(24*n),'<f8').reshape(-1,3)
            # The tracker only tests whether a view contains >=40 laser
            # samples. Preserve this condition while limiting transfer size.
            yield t,m,f.read(12*k)[:12*40]


def run(exe,views,mode='base',seed=0):
    rng=np.random.default_rng(seed)
    data=io.BytesIO(b'IFV1')
    data.seek(4)
    phase=rng.uniform(0,7)
    for t,m,xyz in views:
        if mode=='drop':
            m=m[rng.random(len(m))>=.12]
        elif mode=='noise':
            m=m+rng.normal(0,[.025,.025,.08],m.shape)
        elif mode=='clutter' and len(m) and rng.random()<.4:
            m=np.vstack((m,m[rng.integers(len(m))]+rng.uniform(-24,24,3)))
        elif mode=='gap' and (t+phase)%7<.75:
            m=m[:2]
        data.write(struct.pack('<dII',t,len(m),len(xyz)//12))
        data.write(m.astype('<f8',copy=False).tobytes())
        data.write(xyz)
    r=subprocess.run([exe,'retrack','-','--poses'],input=data.getvalue(),capture_output=True,
                     timeout=45,creationflags=subprocess.CREATE_NO_WINDOW)
    return json.loads(r.stdout)


def compare(base,other):
    if not other['ok']:return dict(error=other['error'])
    x,y=map(lambda d:np.array(d['trajectory']),(base,other))
    _,i,j=np.intersect1d(x[:,0],y[:,0],return_indices=True)
    if len(i)<20:return dict(error='Insufficient common times',common=len(i))
    a,b=x[i,2:].reshape(-1,3,4),y[j,2:].reshape(-1,3,4)
    # A different seed frame changes world coordinates. Estimate a single
    # rigid transform across the whole recording, keeping local drift visible.
    p=np.mean(other['markers'],axis=0)
    rot=a[:,:,:3]@b[:,:,:3].transpose(0,2,1)
    q=a[:,:,3]+(rot@(p-b[:,:,3])[:,:,None])[:,:,0]
    u,_,vt=np.linalg.svd(np.median(rot,axis=0))
    if np.linalg.det(u@vt)<0:u[:,-1]*=-1
    ref=u@vt
    offset=np.median(q,axis=0)
    # RMS displacement across six probes 40 mm from the center.
    err=np.sqrt(np.sum((q-offset)**2,axis=1)+40**2*np.sum((rot-ref)**2,axis=(1,2))/3)
    return dict(base=len(x),accepted=len(y),common=len(i),median_mm=float(np.median(err)),
                p95_mm=float(np.percentile(err,95)),max_mm=float(np.max(err)),
                over_2mm=int(np.sum(err>2)),over_5mm=int(np.sum(err>5)))


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--report',type=Path,required=True)
    cli.add_argument('--seeds',type=int,default=1)
    cli.add_argument('--pause',type=float,default=1.)
    cli.add_argument('--stop-at',type=float,required=True)
    cli.add_argument('files',type=Path,nargs='+')
    args=cli.parse_args()
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(),0x40)
    done=set()
    if args.report.exists():
        done={json.loads(row)['key'] for row in args.report.read_text().splitlines()}
    exe=args.engine.resolve(strict=True)
    sources=[]
    for p in args.files:
        views=list(read(p))
        base=run(exe,views)
        if not base['ok']:raise RuntimeError(base['error'])
        sources.append((p,views,base))
    for seed in range(args.seeds):
        for mode in ('noise','clutter','drop','gap'):
            for p,views,base in sources:
                key=f'{p.stem}-{mode}-{seed}'
                if key in done:continue
                if time.time()>=args.stop_at:return
                stats=compare(base,run(exe,views,mode,seed))
                with args.report.open('a',encoding='utf8') as f:
                    print(json.dumps(dict(key=key,source=p.stem,mode=mode,seed=seed,**stats)),file=f)
                time.sleep(max(args.pause,0))
        print('Completed seed',seed,flush=True)


if __name__=='__main__':main()
