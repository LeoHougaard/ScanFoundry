# SPDX-License-Identifier: AGPL-3.0-or-later
"""The installed native application used by the CLI, importer and offline tools."""
import json
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
ENGINE=HERE/'ScanFoundry.exe'


def open_window(*args):
    """The owning window can belong to an earlier process. Read its acknowledgement."""
    child=subprocess.Popen([ENGINE,*args],cwd=HERE,stdin=subprocess.DEVNULL,
                           stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
    with child.stdout:
        line=child.stdout.readline(4096)
    if not line:raise RuntimeError('ScanFoundry closed before reporting its window.')
    reply=json.loads(line)
    if not reply.get('ok'):raise RuntimeError(reply.get('error','Could not open ScanFoundry.'))
    return reply
