# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local single-owner protocol shared by the desktop and command line."""
import json
import os
import msvcrt
import uuid
import subprocess
import time
from pathlib import Path
from contextlib import contextmanager

STATE=Path(os.environ["LOCALAPPDATA"])/"Inspire Fusion"
STATUS=STATE/'status.json'


def write_json(path,data):
    tmp=path.with_suffix('.'+uuid.uuid4().hex+'.tmp')
    try:
        tmp.write_text(json.dumps(data),encoding='utf-8')
        for i in range(6):
            try:
                os.replace(tmp,path)
                return
            except PermissionError:
                time.sleep(.01)
        os.replace(tmp,path)
    finally:tmp.unlink(missing_ok=True)


def read_json(path):
    try:return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):return {}


def owner():
    STATE.mkdir(exist_ok=True)
    f=(STATE/'camera.lock').open('a+b')
    f.seek(0)
    try:msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
    except OSError:
        f.close()
        return None
    return f


def old_process():
    # Detect earlier builds that did not implement the lock, plus vendor apps.
    r=subprocess.run(['tasklist.exe','/FO','CSV','/NH'],capture_output=True,creationflags=subprocess.CREATE_NO_WINDOW)
    for name in ('inspire-mf.exe','RevoScan6.exe','RevoMetro.exe'):
        if b'"'+name.lower().encode()+b'",' in r.stdout.lower():return name


def status():
    f=owner()
    if f is None:
        d=read_json(STATUS)
        return {**d,'active':True,'age_s':round(time.time()-d.get('time',time.time()),2)}
    f.close()
    busy=old_process()
    return dict(active=bool(busy),phase='external' if busy else 'idle',process=busy,last=read_json(STATUS))


def command(action,expected=None):
    d=status()
    if not d['active'] or not d.get("session") or d['phase'] in ('done','failed','stopping'):
        raise ValueError("No controllable capture. Use status to check ownership.")
    if expected and expected!=d['session']:raise ValueError("Session ID changed.")
    if d.get('operation')=='plate' and action!='stop':raise ValueError("Only stop is available during calibration.")
    path=STATE/(d['session']+'.json')
    write_json(path,{'action':action})
    return dict(session=d['session'],requested=action)


@contextmanager
def controlled(s):
    lock=owner()
    if lock is None:raise RuntimeError("Scanner in use. Run status.")
    with lock:
        busy=old_process()
        if busy:raise RuntimeError("Camera busy or scanner software open: "+busy)
        sid=uuid.uuid4().hex
        request=STATE/(sid+'.json')
        def publish(phase,**extra):
            write_json(STATUS,dict(session=sid,pid=os.getpid(),phase=phase,time=time.time(),
                active=phase not in ('done','failed'),**s.stats,**extra))
        publish('starting')
        started=time.monotonic()
        last=0.
        def progress(count,hits,lines,locked):
            nonlocal last
            now=time.monotonic()
            if now-last<.25:return
            last=now
            data=read_json(request)
            action=data.get('action')
            if action:
                request.unlink(missing_ok=True)
                if action=='stop':s.stop.set()
                elif action=='pause':s.record.clear()
                elif action=='record':s.record.set()
            phase='stopping' if s.stop.is_set() else ('recording' if locked else 'tracking_lost') if s.record.is_set() else 'preview'
            publish(phase,elapsed_s=round(now-started,2),visible_markers=count,
                    matched_markers=s.tracker.support if locked else 0,points_in_view=hits,lines=lines,
                    marker_fit_mm=round(s.tracker.rms,4) if locked else None)
        try:
            yield progress
        except BaseException as e:
            publish('failed',error=str(e))
            raise
        else:publish('done')
        finally:request.unlink(missing_ok=True)
