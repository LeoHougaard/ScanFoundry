# SPDX-License-Identifier: AGPL-3.0-or-later
"""Second-stage offline comparison with area-weighted reverse validation."""
import argparse
import ctypes
import io
import json
from pathlib import Path
import time
from offline_validation import find, simulated, trial
from native_engine import ENGINE
from validate_recordings import read_views, split, run_trial


def settings(finalists=False):
    if finalists:
        yield from [('standard',0,.2,1),('balanced',1,.2,1),('standard',0,.2,1.5),
                    ('standard',0,.2,2),('incidence',.5,.12,1.5),('standard',0,.35,1.5)]
        return
    # Hold grid and support fixed within each set. Include low-density
    # surfaces where a hard repeat requirement would remove valid detail.
    for pitch,support in [(.20,1),(.20,1.5),(.12,1.5),(.35,1.5)]:
        for method,w in [('standard',0),('balanced',.5),('balanced',1)]:
            yield method,w,pitch,support


def cases(args):
    if args.mode=='recorded':
        for path in args.views:
            data=read_views(path,args.engine)
            for period in [.45,1.2,2.4,4.8]:
                for fold in range(2):
                    try:archive,ref=split(data,period,fold,bidirectional=True)
                    except ValueError as exc:
                        print(path.name,str(exc),flush=True)
                        break
                    yield f'{path.stem}-{period}-{fold}',archive,ref
        return
    for name in args.blocks:
        yield name,find(name),None
    for seed in range(args.first,args.first+args.seeds):
        for mat in ('matte','sparse','reflective'):
            for kind in ('sphere','ring','step'):
                with io.BytesIO() as stream:
                    ref=simulated(stream,kind,mat,seed)
                    yield f'{kind}-{mat}-{seed}',stream,ref


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--engine',type=Path,default=ENGINE)
    cli.add_argument('--mode',choices=['recorded','artifacts'],required=True)
    cli.add_argument('--report',type=Path,required=True)
    cli.add_argument('--stop-at',type=float,required=True)
    cli.add_argument('--pause',type=float,default=2)
    cli.add_argument('--views',nargs='+',type=Path,default=[])
    cli.add_argument('--blocks',nargs='+',default=[])
    cli.add_argument('--first',type=int,default=24)
    cli.add_argument('--seeds',type=int,default=24)
    cli.add_argument('--finalists',action='store_true',help='Compare selected settings after a tracking change')
    args=cli.parse_args()
    args.engine=args.engine.resolve(strict=True)
    ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(),0x40)
    done=set()
    if args.report.exists():
        for line in args.report.read_text().splitlines():
            row=json.loads(line)
            if 'error' not in row:done.add(row['key'])
    evaluate=run_trial if args.mode=='recorded' else trial
    for case,data,ref in cases(args):
        for params in settings(args.finalists):
            if time.time()>=args.stop_at:return
            key=case+'-'+str(params)
            if key in done:continue
            stats=(evaluate(args.engine,params,data,ref) if args.mode=='recorded'
                   else evaluate(args.engine,data,params,ref))
            if stats.get('error') and 'Insufficient' not in stats['error']:
                raise RuntimeError(stats['error'])
            row=dict(key=key,case=case,settings=params,**stats)
            with args.report.open('a',encoding='utf8') as f:print(json.dumps(row),file=f)
            time.sleep(max(0,args.pause))
        print(case,flush=True)


if __name__=='__main__':main()
