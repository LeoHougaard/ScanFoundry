# SPDX-License-Identifier: AGPL-3.0-or-later
import unittest
from unittest.mock import patch
import numpy as np
from block import measure
from gauge_validation import drilled
from study import vertices


class BlockTest(unittest.TestCase):
    def sample(self,omit=False):
        rng=np.random.default_rng(123)
        a=[]
        for axis,edges in enumerate([[-38,38],[-12,12],[47]]):
            for edge in edges:
                if omit and edge==38:continue
                p=rng.uniform([-38,-12,3],[38,12,47],(2500,3))
                p[:,axis]=edge
                a.append(p)
        for edge in [-8,8]:
            p=rng.uniform([-25,-12,4],[25,12,46],(5000,3))
            p[:,1]=edge
            a.append(p)
        q=np.vstack(a)
        q[:,:2]=q[:,:2]@np.array([[.8,.6],[-.6,.8]])
        return q+rng.normal(0,.035,q.shape)

    def test_exterior_faces(self):
        with patch('block.cloud',return_value=(self.sample(),.05)):
            report=measure(None,[25,50,75])
        np.testing.assert_allclose([d['mm'] for d in report['dimensions']],[24,47,76],atol=.08)

    def test_missing_end(self):
        with patch('block.cloud',return_value=(self.sample(True),.05)):
            report=measure(None,[25,50,75])
        self.assertLess(len(report['dimensions']),3)

    def test_empty(self):
        with patch('block.cloud',return_value=(np.empty((0,3)),.05)):
            self.assertEqual(measure(None,[25,50,75])['dimensions'],[])

    def test_bright_bevels_and_raised_discs(self):
        p,true,base=drilled(42)
        a=measure(p,[11,22,33],base='support')
        b=measure(p,[110,220,330])
        self.assertTrue(a['support_plane']['usable'])
        self.assertAlmostEqual(a['support_plane']['center_z_mm'],base,delta=.025)
        self.assertFalse(a['underside_observed'])
        read=lambda r:[d['mm'] for d in r['dimensions']]
        self.assertEqual(read(a),read(b))
        np.testing.assert_allclose(read(a),true,atol=.05)
        self.assertEqual(a['dimensions'][1]['kind'],'top to surrounding support')
        self.assertLess(a['top_to_markers_mm'],true[1]-.1)
        self.assertGreater(np.mean(abs(np.array(read(measure(p,true,method='legacy')))-true)),.2)

    def test_marker_plane_is_only_a_fallback(self):
        for kw in (dict(floor=False),dict(one_sided=True)):
            p,true,_=drilled(7,**kw)
            strict=measure(p,true,base='support')
            self.assertFalse(strict['support_plane']['usable'])
            self.assertEqual(len(strict['dimensions']),2)
            self.assertFalse(any('reference_mm' in d for d in strict['dimensions']))
            automatic=measure(p,true)
            self.assertIn('top to marker plane',[d['kind'] for d in automatic['dimensions']])

    def test_false_faces(self):
        for options in [dict(omit=(2,1)),dict(omit=(0,1)),dict(taper=.045)]:
            with self.subTest(**options):
                p,true,_=drilled(42,**options)
                result=measure(p,true)
                self.assertLess(len(result['dimensions']),3)

    def test_invalid_arguments(self):
        for values in ([0,2,3],[np.nan,3,4],[1,2,np.inf],[1,2]):
            with self.assertRaises(ValueError):measure(None,values)
        with self.assertRaises(ValueError):measure(None,[1,2,3],method='legacy',base='support')

    def test_study_ignores_unused_vertices_and_rejects_bad_faces(self):
        p=np.eye(4,3,dtype='<f4')
        b=(4).to_bytes(4,'little')+p.tobytes()
        np.testing.assert_array_equal(vertices(b+np.arange(3,dtype='<i4').tobytes(),1),p[:3])
        for invalid in [b'',b,b+np.array([0,1,4],'<i4').tobytes()]:
            with self.assertRaises(ValueError):vertices(invalid,1)


if __name__=='__main__':unittest.main()
