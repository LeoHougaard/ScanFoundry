# SPDX-License-Identifier: AGPL-3.0-or-later
"""Paired offline check for INSPIRE 2 marker locations, with no device access."""
import argparse
import json
import os
from pathlib import Path
import subprocess
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from laser import nearest,fit,apply
from inspire import DIRECT
from native_engine import ENGINE


def paired(path,exe):
 import subprocess
 result=subprocess.run([exe,'replay',path,'--targets'],capture_output=True,timeout=120,
  creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS|subprocess.CREATE_NO_WINDOW)
 info=json.loads(result.stdout)
 if not info.get('ok'):raise ValueError(info)
 pairs=info.pop('target_pairs')
 return [np.array(x).reshape(-1,8) for x in pairs],info


def errors(pairs,withheld=True):
    # Reuse the original correspondences on both sides of the comparison.
    # Train/probe frame indices were 0 modulo 4 (the first ten are skipped
    # by the native replay). Require both ends of the pair to be unseen.
    keep=lambda k:not withheld or (k+10)%4!=0
    raw=[];chords=[];miss=[];epi=[]
    for k,p in enumerate(pairs):
        if keep(k) and len(p):epi.extend(p[:,6:])
    for k,(a,b) in enumerate(zip(pairs,pairs[1:])):
        if not (keep(k) and keep(k+1)) or not len(a) or not len(b):continue
        i,j=nearest(a[:,:3],b[:,:3],11.)
        if len(i)<3:continue
        x=a[i,:6].reshape(-1,2,3)
        y=b[j,:6].reshape(-1,2,3)
        u,v=np.triu_indices(len(i),1)
        delta=np.linalg.norm(x[u]-x[v],axis=2)-np.linalg.norm(y[u]-y[v],axis=2)
        raw.extend(abs(delta))
        # Remove correspondence switches, which can move an entire marker
        # diameter in sparse recordings. Reject using only the original fit.
        bad=np.zeros((len(i),len(i)),bool)
        bad[u,v]=abs(delta[:,0])>1.25
        bad|=bad.T.copy()
        chosen=np.ones(len(i),bool)
        while bad.any():
            reject=np.argmax(bad.sum(1))
            chosen[reject]=False
            bad[reject]=False;bad[:,reject]=False
        if chosen.sum()<3:continue
        chords.extend(abs(delta[chosen[u]&chosen[v]]))
        if chosen.sum()<5:continue
        for k in np.flatnonzero(chosen):
            training=chosen.copy();training[k]=False
            try:
                pair=[]
                for variant in (0,1):
                    pose=fit(x[training,variant],y[training,variant])
                    pair.append(np.linalg.norm(apply(x[k,variant],pose)-y[k,variant]))
                miss.append(pair)
            except ValueError:
                continue
    return dict(all_chords_mm=raw,consistent_chords_mm=chords,
                held_out_position_mm=miss,right_minus_left_px=epi)


def summarise(data):
    report={}
    for name,values in data.items():
        if not len(values):
            report[name]={'n':0}
            continue
        a=np.asarray(values)
        p=np.percentile(a,[50,90,95,99],axis=0)
        report[name]=dict(n=len(a),median=p[0].round(5).tolist(),p90=p[1].round(5).tolist(),
                          p95=p[2].round(5).tolist(),p99=p[3].round(5).tolist())
        if name.endswith('_px'):
            report[name]['mad']=np.median(abs(a-p[0]),axis=0).round(5).tolist()
    return report


def evaluate(exe,paths,withheld=True):
    report=dict(columns=['previous','refined'],withheld_frames_only=withheld,recordings=[])
    pooled={}
    for p in paths:
        pairs,info=paired(p,exe)
        info.pop('fps',None)
        result=errors(pairs,withheld)
        report['recordings'].append(dict(source=p.name,**info,metrics=summarise(result)))
        for k,v in result.items():pooled.setdefault(k,[]).extend(v)
    report['pooled']=summarise(pooled)
    return report


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--all-frames',action='store_true')
    cli.add_argument('path',type=Path,nargs='*')
    args=cli.parse_args()
    files=args.path or sorted(DIRECT.glob('*_stereo.bin'))
    if not files:cli.error('No saved stereo replay files.')
    print(json.dumps(evaluate(args.engine,files,not args.all_frames),indent=2))
