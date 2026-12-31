# SPDX-License-Identifier: AGPL-3.0-or-later
"""Measure reconstruction on held-out pose batches. Reads NPZ, never opens USB."""
import argparse
import ctypes
import json
from pathlib import Path

from validate_recordings import mesh_trial, np, split
from native_engine import ENGINE

PRESETS=('general','small','metal','dark','multiple','large')


def compare(source,engine,baseline=None,periods=(24,),preset=None):
    """All modes see the same training archive and the same evaluation points."""
    with np.load(source,allow_pickle=False) as scan:
        frames=np.split(scan['xyz'],np.cumsum(scan['lengths'])[:-1])
        data=(scan['markers'],np.arange(len(frames)),scan['poses'],scan['errors'],frames)
        if preset is None:
            code=int(scan['object'].item()) if 'object' in scan else -1
            preset=PRESETS[code] if 0<=code<len(PRESETS) else 'general'
    methods=[(k,engine,['--evidence',k]) for k in ('all','adaptive','blue')]
    if baseline:
        methods.insert(0,('previous',baseline,[]))
    for period in periods:
        if period<1 or period>=len(frames):
            raise ValueError('Batch size must be positive and smaller than the recording')
        for fold in (0,1):
            train,test=split(data,period,fold,True)
            for mode,program,options in methods:
                score=mesh_trial(program,['--object',preset,*options],train,test)
                yield dict(source=source.name,object=preset,period=period,fold=fold,mode=mode,**score)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine',type=Path,default=ENGINE)
    parser.add_argument('--baseline',type=Path,help='Previous native build for a paired comparison')
    parser.add_argument('--object',choices=PRESETS)
    parser.add_argument('--period',type=int,action='append',help='Frames per batch, default 24. May be repeated.')
    parser.add_argument('scans',type=Path,nargs='+')
    args=parser.parse_args()
    ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1),0x4000)
    for source in args.scans:
        for result in compare(source,args.engine,args.baseline,args.period or (24,),args.object):
            print(json.dumps(result),flush=True)


if __name__=='__main__':
    main()
