# SPDX-License-Identifier: AGPL-3.0-or-later
"""Passive Y16 probe. Never send a HID command or infer metric depth."""
from pathlib import Path
import subprocess
import numpy as np


def probe():
    program = Path(__file__).with_name('inspire-mf.exe')
    try:
        r = subprocess.run([str(program),'--read'],capture_output=True,timeout=9,
                           creationflags=subprocess.CREATE_NO_WINDOW)
    except subprocess.TimeoutExpired:
        return "No completed burst in 9 seconds. The camera may be idle or busy."
    if r.returncode:
        return r.stderr.decode(errors='replace').strip() or 'Reader failed.'
    if not r.stdout or len(r.stdout) % (640*512*2):
        return "No complete frames received."
    frames = np.frombuffer(r.stdout,'<u2').reshape(-1,512,640)
    return (f"{len(frames)} Y16 frames, 640 x 512. "
            f"Nonzero in top 128 rows: {np.count_nonzero(frames[:,:128])/frames[:,:128].size:.2%}. "
            f"Remaining rows: {np.count_nonzero(frames[:,128:])/frames[:,128:].size:.2%}. "
            f"Nonzero words below row one in first frame: {np.count_nonzero(frames[0,1:])}. "
            f"Changed words first to last: {np.count_nonzero(frames[0]!=frames[-1])}. "
            "Raw sensor words only. No distance interpretation.")


if __name__=='__main__':
    print(probe())
