# SPDX-License-Identifier: AGPL-3.0-or-later
import unittest
import struct
import sqlite3
import tempfile
from pathlib import Path
from fusion import grid, integrate, surface, GPU, priority
from frames import laser, depth, snapshot
import numpy as np


class TestFusion(unittest.TestCase):
    def test_laser_record(self):
        raw = struct.pack('<6I3f',4,1,0,20,1,0,1.25,-10.,250.)
        np.testing.assert_array_equal(laser(raw),[[1.25,-10.,250.]])
        with self.assertRaises(ValueError):
            laser(raw[:-1])

    def test_depth_mask(self):
        blob = struct.pack('<4If',16,16,1,0,.1) + bytes([4])+bytes(31)+struct.pack('<H',2000)
        np.testing.assert_allclose(depth(blob,(32,32,20,0,4,0,20,2)),[[0,-20,200]])

    def test_snapshot_leaves_source_intact(self):
        with tempfile.TemporaryDirectory() as td:
            folder = Path(td)
            (folder/'cache').mkdir()
            db = sqlite3.connect(':memory:')
            db.executescript("create table FrameVersion(version integer);insert into FrameVersion values(2);")
            raw = b'RPAlgo_file_sys\0'+db.serialize()[16:]
            db.close()
            f = folder/'cache/frames.dataset'
            f.write_bytes(raw)
            with snapshot(folder) as copy:
                with self.assertRaises(sqlite3.OperationalError):
                    copy.execute('delete from FrameVersion')
            self.assertEqual(f.read_bytes(),raw)

    def test_plane_on_gpu(self):
        # A known flat patch viewed from four translated camera positions.
        a,b = np.mgrid[-4:4:.10,-4:4:.10]
        pts = np.column_stack((a.ravel(),b.ravel(),np.full(a.size,250.07))).astype('f4')
        data = []
        for x in (-5.,-2.,2.,5.):
            pose = np.eye(4,dtype='f4')[:3]
            pose[0,3]=x
            data.append((pts-pose[:,3],pose))
        region = grid(pts,.2)
        with GPU() as gpu:
            gpu.setup()
            field,frames,n = integrate(gpu,data,region,2,print)
        self.assertEqual(frames,4)
        self.assertEqual(n,4*len(pts))
        mesh = surface(field,region,True,True)
        self.assertGreater(mesh.GetNumberOfPolys(),2500)
        np.testing.assert_allclose(mesh.GetBounds()[4:],250.07,atol=.015)


if __name__=='__main__':
    priority()
    unittest.main()
