# SPDX-License-Identifier: AGPL-3.0-or-later
"""In-memory mesh from the native reconstruction engine. No exports or USB."""
import json
import subprocess
import numpy as np


def geometry(data,count):
    n=int.from_bytes(data[:4],'little')
    if not (0<n<=12000000 and 0<count<=12000000 and len(data)==4+12*(n+count)):
        raise ValueError('Invalid or incomplete study result.')
    p=np.frombuffer(data,'<f4',3*n,4).reshape(-1,3)
    ids=np.frombuffer(data,'<i4',3*count,4+12*n).reshape(-1,3)
    if not np.isfinite(p).all() or ids.min()<0 or ids.max()>=n:
        raise ValueError('Invalid mesh geometry.')
    return p,ids


def vertices(data,count):
    p,ids=geometry(data,count)
    return p[np.unique(ids)]


def reconstruct(engine,path,args):
    r=subprocess.run([engine,'study',path,*args],capture_output=True,timeout=180,
                     creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    header,_,data=r.stdout.partition(b'\n')
    if not header:raise RuntimeError('Native mesh study failed.')
    info=json.loads(header)
    if not info.get('ok') or r.returncode:raise RuntimeError(info.get('error','Mesh study failed.'))
    return vertices(data,info['triangles']),info
