# SPDX-License-Identifier: AGPL-3.0-or-later
import unittest
from pathlib import Path

if not Path(__file__).with_name('calibration.json').is_file():
    raise unittest.SkipTest("Requires scanner-specific calibration.json")

import numpy as np
from laser import Stripes, Tracker, apply, Q, triangulate
from gpu import GPU


class TestLaser(unittest.TestCase):
    def test_projection(self):
        xyz=np.array([[6.,4.,233.],[5.,7.,360.]])
        x,y,z=xyz.T
        l=x*Q[2,3]/z-Q[0,3]
        r=l-(Q[2,3]/z-Q[3,3])/Q[3,2]
        v=y*Q[2,3]/z-Q[1,3]
        np.testing.assert_allclose(triangulate(l,r,v),xyz,atol=1e-4)

    def test_change_and_blank(self):
        gray=np.zeros((1024,1280),'u1')
        with GPU() as gpu:
            gpu.setup("laser.cl")
            lines=Stripes(gpu)
            for column in [240,400,900,113,558,815,725,126]:
                gray.fill(0)
                gray[:,column-1:column+2]=240
                lines.extract(gray,gray)
                self.assertTrue(np.all(lines.out[:,40,column]>0))
                self.assertEqual(np.count_nonzero(lines.out),2048)
                np.testing.assert_allclose(lines.out[:,:,column],column,atol=.001)
                gray.fill(0)
                pts,_=lines.extract(gray,gray)
                self.assertEqual(len(pts),0)
                self.assertFalse(lines.out.any())
            gray.fill(lines.threshold.value-1)
            lines.out.fill(np.nan)
            xyz,hits=lines.extract(gray,gray)
            self.assertEqual((xyz.shape,hits.shape),((0,3),(0,4)))
            self.assertFalse(lines.out.any())

    def test_camera_edges_do_not_bleed_into_other_camera(self):
        gray=np.zeros((1024,1280),'u1')
        left=gray.copy()
        left[-5:,238:243]=255
        with GPU() as gpu:
            gpu.setup("laser.cl")
            lines=Stripes(gpu)
            lines.extract(left,gray)
            self.assertGreater(lines.out[0,-1,240],0)
            self.assertFalse(lines.out[1].any())

    def test_rigid_motion(self):
        rng=np.random.default_rng(4)
        ref=np.array([[-33,2,3],[-20,20,2],[9,32,0],[30,24,0],[27,-6,3],[18,-22,1],[-17,-19,0]],float)
        center=np.array([30,20,280])
        tracker=Tracker()
        for t in np.arange(0,6.3,.065):
            s,c=np.sin(t),np.cos(t)
            p=ref@np.array([[c,-s,0],[s,c,0],[0,0,1]])+center
            pose=tracker.update(p[rng.permutation(len(p))])
            self.assertIsNotNone(pose)
            np.testing.assert_allclose(apply(p,pose),ref+center,atol=1e-5)
        self.assertIsNone(tracker.update(p[:4]))


if __name__=='__main__':
    unittest.main()
