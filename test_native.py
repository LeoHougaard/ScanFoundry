# SPDX-License-Identifier: AGPL-3.0-or-later
"""Offline checks. No camera activation or user interface automation."""
import json
from pathlib import Path
import subprocess
import unittest
import tempfile
import os
import shutil
import zlib
from unittest.mock import patch
import numpy as np

from native_engine import HERE, ENGINE as EXE
EXPORTS=HERE.parent/'Exports'/'Inspire Fusion'
HAS_CALIBRATION=(HERE/'calibration.json').is_file()
requires_calibration=unittest.skipUnless(HAS_CALIBRATION, 'Requires scanner-specific calibration.json')


def surface_fixture(path,seed,translation=(0.,0.,0.),angle=0.,flat=False):
    rng=np.random.default_rng(seed)
    dots=np.array([[-32,25,310],[31,26,310],[-27,-23,310],[35,-20,310],
                   [-43,-11,310],[9,33,310],[8,-35,310]],'<f8')
    poses=[];sequences=[]
    theta=np.deg2rad(angle)
    c,s=np.cos(theta),np.sin(theta)
    R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    for axis,side in [(0,-1),(0,1),(1,-1),(1,1),(2,-1)]:
        if flat and axis!=2:continue
        half=np.array([33,18,15])
        pts=rng.uniform(-half,half,(23000,3))
        pts[:,axis]=side*half[axis]
        pts=pts@R.T+rng.normal(0,.028,pts.shape)+np.array(translation)+[0,0,288]
        pose=np.eye(3,4)
        if axis!=2:pose[axis,3]=side*180
        poses.append(pose)
        sequences.append(pts-pose[:,3])
    np.savez(path,markers=dots,poses=np.array(poses,dtype='<f4'),
             lengths=np.array(list(map(len,sequences)),dtype='<i4'),xyz=np.concatenate(sequences).astype('<f4'))


def upright_fixture(path,seed,center=(0.,0.,0.),yaw=0.,size=1.):
    """An asymmetric part with a nearly rectangular silhouette."""
    surface_fixture(path,seed)
    with np.load(path) as archive:data={k:archive[k] for k in archive.files}
    angle=np.radians(yaw)
    rotation=np.array([[np.cos(angle),-np.sin(angle),0.],[np.sin(angle),np.cos(angle),0.],[0.,0.,1.]])
    poses=data['poses']
    xyz=data['xyz']+np.repeat(poses[:,:,3],data['lengths'],axis=0)-[0,0,288.]
    x,y,z=xyz.T.copy()
    xyz[:,2]+=1.3*np.tanh((x-7)/6)+.4*np.sin(.22*y+.25*x)
    xyz[:,1]+=.48*np.sin(.2*x+.08*z)
    xyz[:,0]+=.45*np.sin(.24*y+.02*z)
    xyz=(xyz*size)@rotation.T+center+[0.,0.,288.]
    poses[:,:,:3]=rotation
    poses[:,:,3]=poses[:,:,3]@rotation.T
    data['xyz']=((xyz-np.repeat(poses[:,:,3],data['lengths'],axis=0))@rotation).astype('<f4')
    data['errors']=np.full(len(poses),.07,dtype='<f8')
    np.savez(path,**data)


def evidence_fixture(path,offsets=(-45,-30,-14,0,14,30,45),plate=True,fit=True):
    markers=np.array([[-38,26,300],[36,33,300],[-39,-32,300],[32,-26,300],
                      [2,42,300],[3,-42,300]],'<f8')
    def grid(low,high,height,step,dx=0):
        x,y=np.mgrid[low:high:step,low:high:step]
        return np.stack((x+dx,y,x*0+height),2).reshape(-1,3)
    part=grid(-10,10,280.1,.23)
    support=grid(-31,31,300,.6)
    stripe=grid(-4,4,270.2,.1,32)
    poses=np.tile(np.eye(3,4,dtype='<f4'),(len(offsets),1,1))
    poses[:,0,3]=offsets
    frames=[]
    for i,dx in enumerate(offsets):
        blocks=[part]
        if not i:blocks.append(stripe)
        if plate:blocks.append(support)
        frames.append(np.vstack(blocks)-[dx,0,0])
    data=dict(markers=markers,poses=poses,object=np.array([0],'<i4'),
              lengths=np.array(list(map(len,frames)),'<i4'),xyz=np.vstack(frames).astype('<f4'))
    if fit:data['errors']=np.full(len(offsets),.09,'<f8')
    np.savez(path,**data)
    return len(part)*len(offsets),len(stripe),len(support)*len(offsets) if plate else 0


@unittest.skipUnless(EXE.is_file(),'Build Scan.exe first')
class Native(unittest.TestCase):
    def invoke(self,*args,ok=True):
        r=subprocess.run([EXE,*args],cwd=HERE,capture_output=True,timeout=25)
        data=json.loads(r.stdout)
        self.assertEqual(r.returncode,0 if ok else 1,data)
        self.assertEqual(data['ok'],ok,data)
        return data

    def check_viewer(self,*paths):
        # A fresh checkout can exercise capture readers, but the desktop
        # self-test must report a missing camera model until one is supplied.
        d=self.invoke('check',*paths,ok=HAS_CALIBRATION)
        if not HAS_CALIBRATION:
            self.assertIn('Missing calibration.json',d['error'])
        return d

    def test_one_desktop(self):
        version=self.invoke('version')
        self.assertEqual(version['app'],'Scan')
        self.assertRegex(version['build'],r'^\d{4}\.\d{1,2}\.\d{1,2}\.\d{1,4}$')
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'fixture scan.npz'
            surface_fixture(path,2511)
            original=path.read_bytes()
            data=self.invoke('test-launch',path)
            self.assertEqual(data['build'],version['build'])
            self.assertFalse(data['camera_started'])
            self.assertTrue(data['reused'] and data['protected'])
            self.assertEqual(data['samples'],115000)
            self.assertEqual(path.read_bytes(),original)
            self.assertEqual([path],list(Path(root).iterdir()))

    def test_hidden_viewer(self):
        captures=sorted((EXPORTS/'Laser').glob('Laser_*.npz'))
        d=self.check_viewer(*captures[-1:])
        if not HAS_CALIBRATION:return
        self.assertTrue(d['desktop'] and d['calibration'] and d['gpu'])
        self.assertTrue(d['spacemouse_registered'])
        self.assertIsInstance(d['spacemouse_connected'],bool)
        self.assertIsInstance(d['spacemouse_kmj_mice'],int)
        self.assertIsInstance(d['mouse_raw_registered'],bool)
        self.assertEqual(d['spacemouse_wheel_filter'],d['spacemouse_connected'] and
                         d['mouse_raw_registered'] and d['spacemouse_kmj_mice']>0)
        self.assertEqual(d['reserve_bytes'],100_000_000_000)
        self.assertEqual(d['capture_shortfall_bytes'],max(0,d['reserve_bytes']+800000000-d['available_bytes']))
        self.assertEqual(d['capture_budget_bytes'],800000000)
        self.assertEqual(d['desktop_capture_shortfall_bytes'],max(0,d['capture_budget_bytes']-d['available_bytes']))

    def test_capture_storage(self):
        import inspire
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'test.npz'
            p.write_bytes(b'12345')
            self.assertEqual(inspire.describe(p)['file_bytes'],{'npz':5})
            p.with_suffix('.ply').write_bytes(b'xyz')
            p.with_suffix('.json').write_bytes(b'{}')
            (p.parent/'test_mesh_1.ply').write_bytes(b'separate export')
            result=inspire.describe(p)
            self.assertEqual(result['file_bytes'],{'npz':5,'ply':3,'json':2})
            self.assertEqual(result['capture_bytes'],10)

    def test_blue_requires_independent_agreement(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'test.npz'
            markers=np.array([[0,0,300],[15,18,300],[-30,12,300],[-35,-28,300],[15,-30,300]],'<f8')
            def check(offsets,error=.1):
                n=len(offsets)
                poses=np.tile(np.eye(3,4,dtype='<f4'),(n,1,1))
                poses[:,0,3]=offsets
                samples=np.vstack([np.tile([.1-offset,.1,270.1],(20,1)) for offset in offsets]).astype('<f4')
                np.savez(p,xyz=samples,poses=poses,lengths=np.full(n,20,'<i4'),markers=markers,errors=np.full(n,error,'<f8'))
                result=self.invoke('coverage',p)
                self.assertEqual(result['observed_cells'],1)
                self.assertEqual(result['red_cells'],int(n==1))
                self.assertEqual(result['gold_cells']+result['red_cells']+result['blue_cells'],1)
                return result['blue_cells']
            self.assertEqual(check([0]),0)
            self.assertEqual(check([0]*30),0)
            self.assertEqual(check([0,15,25]),0)
            self.assertEqual(check([0,5,15,25],.4),0)
            self.assertEqual(check([0,5,15,25]),1)
            def score(offsets,error=.1):
                check(offsets,error)
                return self.invoke('coverage',p)['repeat_support']
            stationary=score([0]*48)
            moving=score([-75,0,75,0]*12)
            self.assertGreater(moving,stationary+.4)
            self.assertGreater(moving,score([-75,0,75,0]*2))
            self.assertGreater(moving,score([-75,0,75,0]*12,.4))
            self.assertLessEqual(moving,1)

    def test_low_gain_requires_revisits(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'hold.npz'
            n=150
            xyz=np.c_[np.arange(25),np.zeros(25),np.full(25,270.)]
            np.savez(path,xyz=np.tile(xyz,(n,1)).astype('<f4'),
                     poses=np.tile(np.eye(3,4,dtype='<f4'),(n,1,1)),
                     lengths=np.full(n,25,'<i4'),errors=np.full(n,.08,'<f8'),
                     markers=np.array([[0,0,300],[15,18,300],[-30,12,300],[-35,-28,300],[15,-30,300]],'<f8'))
            report=self.invoke('coverage',path)
            self.assertTrue(report['low_recent_gain'])
            self.assertLess(report['repeat_support'],.25)

    def test_tracking_discs_need_confirmed_arcs_and_no_raised_wall(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'plate.npz'
            def trial(wall=False,filled=False,single=False):
                evidence_fixture(path,plate=False)
                with np.load(path) as saved:data=dict(saved)
                markers=data['markers']
                markers[0]=[13,0,300]
                theta=np.linspace(0,2*np.pi,96,endpoint=False)
                ring=np.c_[3*np.cos(theta),3*np.sin(theta),np.full(len(theta),-1.25)]
                dots=markers[:1] if single else markers
                pts=np.vstack([center+ring for center in dots])
                if wall:pts=np.vstack((pts,ring+markers[0]-[0,0,2]))
                if filled:pts=np.vstack((pts,ring*.25+markers[0]-[0,0,1.]))
                frames=np.split(data['xyz'],np.cumsum(data['lengths'])[:-1])
                rows=[np.vstack((f,pts-p[:,3])) for f,p in zip(frames,data['poses'])]
                data['lengths']=np.array([len(x) for x in rows],'<i4')
                data['xyz']=np.vstack(rows).astype('<f4')
                np.savez(path,**data)
                return self.invoke('mesh',path,'--part','--dry-run')['marker_samples_removed']
            self.assertEqual(trial(),96*7)
            for flags in (['--cut'],['--part','--evidence','all']):
                self.assertEqual(self.invoke('mesh',path,*flags,'--dry-run')['marker_samples_removed'],0)
            self.assertEqual(trial(wall=True),0)
            self.assertEqual(trial(filled=True),0)
            self.assertEqual(trial(single=True),0)

    def test_parallel_walls_are_stable_with_subcell_translation(self):
        from wall_checks import run, walls
        # Move both faces through a full cell. Measure only central patches.
        for offset in (.0,.076,.19,.304):
            case=walls(offset,width=17.29,angle=0,count=90,scatter=.08,seed=2872)
            for mode in ('--fast','--detail'):
                low,high=run(EXE,*case,[mode])
                with self.subTest(mode=mode,offset=offset):
                    self.assertLess(max(abs(low),abs(high)),.020)
                    self.assertLess(abs(high-low),.030)

    def test_volume_seam_preserves_sloped_surface(self):
        from study import geometry
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'slope.npz'
            evidence_fixture(path,plate=False)
            with np.load(path) as saved:data=dict(saved)
            x,y=np.mgrid[-10:10:.16,-10:10:.16]
            surface=np.c_[x.ravel(),y.ravel(),268-.8*y.ravel()]
            def make(extra):
                rows=[np.vstack((surface,extra))-p[:,3] for p in data['poses']]
                np.savez(path,**{**data,'lengths':np.array([len(f) for f in rows],'<i4'),
                                 'xyz':np.vstack(rows).astype('<f4')})
            def run(mode):
                r=subprocess.run([EXE,'study',path,'--cut','--evidence','all','--fast',mode],
                                 capture_output=True,timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
                head,_,b=r.stdout.partition(b'\n')
                result=json.loads(head)
                self.assertTrue(result['ok'],result)
                self.assertAlmostEqual(result['spacing_mm'],.2)
                v,t=geometry(b,result['triangles'])
                return v[t[(np.abs(v[:,0])<15)[t].all(axis=1)]],result['volume_slabs']
            modes=['--surfels','--rays']
            make(np.empty((0,3)))
            reference={m:run(m) for m in modes}
            # Remote patches force a slab boundary through the sloped plane.
            make(np.array([[-44,-44,298],[44,44,237]]))
            for m in modes:
                before,count=reference[m]
                self.assertEqual(count,1)
                self.assertGreater(len(before),10000)
                after,count=run(m)
                self.assertGreaterEqual(count,2)
                np.testing.assert_array_equal(before,after)

    def test_distant_surfaces_keep_requested_grid_and_geometry(self):
        from study import geometry
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'separate.npz'
            evidence_fixture(path,plate=False)
            with np.load(path) as saved:data=dict(saved)
            def build(points):
                rows=[points-p[:,3] for p in data['poses']]
                np.savez(path,**{**data,'lengths':np.array(list(map(len,rows)),'<i4'),
                                 'xyz':np.vstack(rows).astype('<f4')})
                r=subprocess.run([EXE,'study',path,'--full-scene','--feature-mm','.30'],
                                 capture_output=True,timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
                header,_,payload=r.stdout.partition(b'\n')
                info=json.loads(header)
                self.assertTrue(info['ok'],info)
                self.assertEqual(info['spacing_mm'],.12)
                v,t=geometry(payload,info['triangles'])
                return v[t],info['volume_regions']
            x,y=np.mgrid[-10:10:.19,-10:10:.19].reshape(2,-1)
            part=np.c_[x,y,268-.65*y]
            other=np.c_[x-135,y+139,363+.3*x]
            first,n=build(part)
            self.assertEqual(n,1)
            second,n=build(other)
            self.assertEqual(n,1)
            self.assertGreater(min(len(first),len(second)),10000)
            # This box is too large for the fine volume and for the dense
            # surfel index. Both slopes must survive, including their rims.
            both,n=build(np.vstack((part,other)))
            self.assertEqual(n,2)
            np.testing.assert_array_equal(both[both[:,0,0]>-65],first)
            np.testing.assert_array_equal(both[both[:,0,0]<-65],second)

    def test_continuous_scan_cannot_silently_lose_detail(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'slope.npz'
            evidence_fixture(path,plate=False)
            with np.load(path) as saved:data=dict(saved)
            # No clear gap along any axis. The .15 mm maximum grid pitch
            # for a .30 mm feature cannot cover this entire sloping strip.
            x,y=np.mgrid[-55:55:.18,-3:3:.18].reshape(2,-1)
            surface=np.c_[x,x+y,267-.60*x]
            frames=[surface-p[:,3] for p in data['poses']]
            np.savez(path,**{**data,'lengths':np.array(list(map(len,frames)),'<i4'),
                             'xyz':np.vstack(frames).astype('<f4')})
            out=self.invoke('mesh',path,'--full-scene','--dry-run','--feature-mm','.30',ok=False)
            self.assertIn('Grid too coarse',out['error'])
            normal=self.invoke('mesh',path,'--full-scene','--dry-run')
            self.assertGreater(normal['spacing_mm'],.15)
            self.assertEqual(normal['volume_regions'],1)

    def test_repeated_sparse_mesh_keeps_every_patch(self):
        # Many small regions exercise packed transfer and reuse of the
        # same GPU allocation. Compare whole arrays, not just counts.
        from study import geometry
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'patches.npz'
            evidence_fixture(path,plate=False)
            with np.load(path) as saved:data=dict(saved)
            x,y=np.mgrid[-2:2:.18,-2:2:.18].reshape(2,-1)
            centers=np.array([[u,v,h] for u in (-90,-30,30,90)
                              for v in (-80,-40,0,40,80) for h in (240,340)])
            surface=np.vstack([np.c_[x,y,.21*x]+c for c in centers])
            frames=[surface-p[:,3] for p in data['poses']]
            np.savez(path,**{**data,'lengths':np.array(list(map(len,frames)),'<i4'),
                             'xyz':np.vstack(frames).astype('<f4')})
            previous=None
            for _ in range(3):
                r=subprocess.run([EXE,'study',path,'--full-scene','--fast','--evidence','all'],
                                 capture_output=True,timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
                header,_,payload=r.stdout.partition(b'\n')
                info=json.loads(header)
                self.assertTrue(info['ok'],info)
                self.assertEqual(info['spacing_mm'],.2)
                self.assertGreaterEqual(info['volume_regions'],20)
                if previous is not None:self.assertTrue(payload==previous,"Sparse mesh changed between runs")
                previous=payload
            vertices,faces=geometry(previous,info['triangles'])
            centroids=vertices[faces].mean(axis=1)
            for center in centers:
                self.assertGreater(np.sum(np.max(np.abs(centroids-center),axis=1)<3),100)

    def test_remote_patch_does_not_move_existing_surface(self):
        from study import geometry
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'plate.npz'
            evidence_fixture(path,plate=False)
            def region():
                r=subprocess.run([EXE,'study',path,'--cut','--detail'],capture_output=True,
                                 timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
                header,_,payload=r.stdout.partition(b'\n')
                data=json.loads(header)
                self.assertTrue(data['ok'],data)
                self.assertAlmostEqual(data['spacing_mm'],.2)
                v,t=geometry(payload,data['triangles'])
                keep=np.abs(v[:,2]-280)<3
                return v[t[keep[t].all(axis=1)]],data['components']
            before,components=region()
            self.assertEqual(components,1)
            self.assertGreater(len(before),10000)
            with np.load(path) as saved:data=dict(saved)
            frames=np.split(data['xyz'],np.cumsum(data['lengths'])[:-1])
            x,y=np.mgrid[22.85:27.71:.16,-5:4:.16]
            island=np.c_[x.ravel(),y.ravel(),np.full(x.size,291.37)]
            rows=[np.vstack((f,island-p[:,3])) for p,f in zip(data['poses'],frames)]
            data['lengths']=np.array([len(f) for f in rows],'<i4')
            data['xyz']=np.vstack(rows).astype('<f4')
            np.savez(path,**data)
            after,components=region()
            self.assertEqual(components,2)
            np.testing.assert_array_equal(before,after)

    def test_evidence_ignores_single_stripe_and_preserves_history(self):
        import inspire
        with patch.object(inspire,'ENGINE',EXE),tempfile.TemporaryDirectory() as root:
            path=Path(root)/'returns.npz'
            part,stripe,plate=evidence_fixture(path)
            original=path.read_bytes()
            for cmd,full in [('mesh','--full-scene'),('points','--keep-plate')]:
                cli=inspire.main(inspire.parser().parse_args([cmd,str(path),'--evidence','blue','--dry-run']))
                self.assertEqual((cli['evidence'],cli['retained_samples']),('blue',part))
                args=[cmd,path,'--dry-run']
                for mode in [[],['--evidence','blue']]:
                    result=self.invoke(*args,*mode)
                    self.assertEqual(result['evidence'],mode[-1] if mode else 'adaptive')
                    self.assertTrue(result['plate_excluded'] and result['evidence_applied'])
                    self.assertEqual(result['input_samples'],part+stripe)
                    self.assertEqual(result['retained_samples'],part)
                    self.assertEqual(result['blue_samples'],part)
                    self.assertEqual(result.get('nonmanifold_edges',0),0)
                self.assertEqual(self.invoke(*args,'--evidence','all')['retained_samples'],part+stripe)
                scene=self.invoke(*args,'--evidence','all',full)
                self.assertEqual(scene['input_samples'],part+stripe+plate)
                self.assertEqual(scene['retained_samples'],scene['input_samples'])
                self.assertFalse(scene['plate_excluded'] or scene['evidence_applied'])
                self.invoke(*args,'--evidence','invalid',ok=False)
            self.assertEqual(path.read_bytes(),original)
            self.assertEqual([path],list(Path(root).iterdir()))

    def test_main_footprint_checks_vertical_separation(self):
        # All three patches project inside one footprint, each with good
        # fits across independent views. Only the tiny remote one is excluded.
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'cluster.npz'
            expected,_,_=evidence_fixture(path)
            with np.load(path) as archive:data=dict(archive)
            poses=data['poses']
            frames=np.split(data['xyz'],np.cumsum(data['lengths'])[:-1])
            def patch_at(z,radius=1.):
                x,y=np.mgrid[-radius:radius:.21,-radius:radius:.21]
                return np.c_[x.ravel(),y.ravel(),np.full(x.size,z)]
            near=patch_at(276.)
            far=patch_at(222.)
            large=patch_at(248.,5.)
            lower=patch_at(297.)
            def save(*patches):
                parts=[np.vstack([f,np.vstack(patches)-p[:,3]]) for p,f in zip(poses,frames)]
                np.savez(path,**{**data,'lengths':np.array(list(map(len,parts)),'<i4'),
                                  'xyz':np.vstack(parts).astype('<f4')})
            save(near,far,large,lower)
            original=path.read_bytes()
            retained=expected+len(poses)*(len(near)+len(large)+len(lower))
            for cmd in ('points','mesh'):
                for mode in ('adaptive','blue'):
                    result=self.invoke(cmd,path,'--part','--dry-run','--evidence',mode)
                    self.assertEqual(result['remote_samples_removed'],len(far)*len(poses))
                    self.assertEqual(result['retained_samples'],retained)
                for flags in [[],['--part','--evidence','all']]:
                    raw=self.invoke(cmd,path,'--dry-run',*flags)
                    self.assertEqual(raw['remote_samples_removed'],0)
                    self.assertGreaterEqual(raw['retained_samples'],retained+len(poses)*len(far))
            self.assertEqual(path.read_bytes(),original)
            save(near,far,patch_at(248.,9.))
            self.assertEqual(self.invoke('points',path,'--part','--dry-run')['remote_samples_removed'],0)

    def test_agent_surface_options(self):
        import inspire
        with patch.object(inspire,'ENGINE',EXE),tempfile.TemporaryDirectory() as root:
            p=Path(root)/'part.npz'
            expected=sum(evidence_fixture(p))
            def invoke(*args):
                return inspire.main(inspire.parser().parse_args(['mesh',str(p),'--dry-run',*args]))
            info=invoke('--evidence','all','--rays','--full-scene')
            self.assertEqual(info['retained_samples'],expected)
            self.assertEqual(info['estimator'],'rays')
            self.assertFalse(info['detail'])
            with self.assertRaises(ValueError):invoke('--full-scene','--part')
            with self.assertRaises(ValueError):invoke('--rays','--estimator','robust')
            for options in [('--detail','--rays'),('--detail','--fast'),('--align-part',),
                            ('--add',str(p),'--align-part','--refine-alignment'),
                            ('--add',str(p),'--align-part','--picks','a','b')]:
                with self.assertRaises(ValueError):invoke(*options)
            self.assertTrue(invoke()['detail'])
            self.assertFalse(invoke('--fast')['detail'])
            self.assertFalse(invoke('--refine-frames')['frame_fit']['applied'])
            sparse=invoke('--precision')
            self.assertTrue(sparse['precision'])
            self.assertEqual(sparse['repeat_vertices'],0)
            for opts in [('--rays',),('--fast',),('--recorded-depth',),('--evidence','all')]:
                with self.assertRaises(ValueError):invoke('--precision',*opts)
                self.invoke('mesh',p,'--dry-run','--precision',*opts,ok=False)
            thin=invoke('--feature-mm','.30')
            self.assertTrue(thin['detail'])
            self.assertEqual(thin['spacing_mm'],.12)
            self.assertEqual(thin['feature_mm'],.30)
            self.assertFalse(thin['feature_applied'])  # No optical support in this fixture.
            for extra in [('--pitch','.2'),('--fast',),('--rays',),('--recorded-depth',),('--evidence','all')]:
                with self.assertRaises(ValueError):invoke('--feature-mm','.3',*extra)
                self.invoke('mesh',p,'--dry-run','--feature-mm','.3',*extra,ok=False)
            for bad in ('0.01','-1','1.5','0.3mm','nan','inf'):
                self.invoke('mesh',p,'--dry-run','--feature-mm',bad,ok=False)
            self.invoke('mesh',p,'--dry-run','--fixed-fit','narrow',ok=False)

    def test_evidence_never_silently_downgrades_blue(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'part.npz'
            evidence_fixture(path,plate=False)
            self.assertFalse(self.invoke('mesh',path,'--dry-run')['plate_excluded'])
            for options,reason in [({'offsets':[0]},'Too few'),({'fit':False},'Marker fit')]:
                evidence_fixture(path,**options)
                for cmd in ('mesh','points'):
                    result=self.invoke(cmd,path,'--dry-run')
                    self.assertFalse(result['evidence_applied'])
                    self.assertEqual(result['input_samples'],result['retained_samples'])
                    self.assertIn(reason,result['evidence_note'])
                    failure=self.invoke(cmd,path,'--dry-run','--evidence','blue',ok=False)
                    self.assertIn(reason,failure['error'])

    def test_weak_plane_requires_nearby_confirmation(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'reflection.npz'
            offsets=(-40,-25,-1,1,25,40)
            poses=np.tile(np.eye(3,4,dtype='<f4'),(len(offsets),1,1))
            poses[:,0,3]=offsets
            markers=np.array([[-38,26,300],[36,33,300],[-39,-32,300],
                              [32,-26,300],[2,42,300],[3,-42,300]],'<f8')
            def plane(lo,hi):
                x,y=np.mgrid[lo:hi:.16,-6:6:.16]
                return np.stack([x,y,x*0+280.1],2).reshape(-1,3)
            part=plane(-8,8)
            edge=plane(9.1,11.3)
            ghost=edge-[0,0,30]
            # Both patches have equally good plane fits and repeat at a
            # narrow angle. Only the real one has a nearby confirmed face.
            for extra in (edge,ghost):
                seq=[(np.vstack((part,extra)) if abs(x)==1 else part)-[x,0,0] for x in offsets]
                np.savez(path,xyz=np.vstack(seq).astype('<f4'),poses=poses,markers=markers,
                         lengths=np.array(list(map(len,seq)),'<i4'),errors=np.full(len(seq),.08,'<f8'))
                strong=len(part)*len(seq)
                for cmd in ('points','mesh'):
                    result=self.invoke(cmd,path,'--dry-run')
                    self.assertEqual(result['blue_samples'],strong)
                    if extra is edge:self.assertGreater(result['retained_samples'],strong+len(edge))
                    else:self.assertEqual(result['retained_samples'],strong)

    def test_review_toolbar_layout(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'toolbar.npz'
            surface_fixture(path,2511)
            for size in ('--compact','--4k'):
                for layer,mode in [('file','lasso'),('file','advanced'),('points','advanced'),
                                   ('points','lasso'),('mesh','changed'),('mesh','compare')]:
                    with self.subTest(size=size,layer=layer,mode=mode):
                        r=subprocess.run([EXE,'test-layout',path,layer,mode,size],
                                         cwd=HERE,capture_output=True,timeout=25)
                        info,_,bitmap=r.stdout.partition(b'\n')
                        self.assertEqual(r.returncode,0,info)
                        data=json.loads(info)
                        self.assertFalse(data['camera_started'])
                        self.assertTrue(bitmap.startswith(b'BM'))
                        self.assertEqual(data['lasso'],mode=='lasso')
                        self.assertEqual(data['drawer'],mode=='advanced')
                        self.assertEqual(data['view_width']==data['client_width'],mode!='advanced')

    def test_review_at_4k(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'review.npz'
            surface_fixture(path,2511)
            result=self.invoke('test-orbit',path,'--mesh')
            self.assertTrue(result['mouse_checked'])
            self.assertTrue(result['navigation_checked'] and result['switched_layers'])
            self.assertEqual((result['frames'],result['mesh_frames']),(51,17))
            self.assertEqual(result['standard_views'],24)
            self.assertFalse(result['camera_started'])
            self.assertGreater(result['width']*result['height'],2_000_000)
            self.assertGreater(result['min_visible'],0)
            self.assertLess(result['pick_error_mm'],.005)
            check=self.invoke('mesh',path,'--dry-run')
            self.assertEqual(check['object'],'general')
            self.assertEqual(result['triangles'],check['triangles'])
            self.assertEqual([path],list(Path(root).iterdir()))

    def test_cleanup_and_combine(self):
        with tempfile.TemporaryDirectory() as root:
            paths=[Path(root)/f'pass {i}.npz' for i in range(3)]
            for i,path in enumerate(paths):surface_fixture(path,2511+i)
            original=[path.read_bytes() for path in paths]
            r=self.invoke('test-edit',*paths)
            self.assertFalse(r['camera_started'])
            self.assertGreater(r['deleted'],0)
            self.assertGreater(r['triangles'],0)
            self.assertEqual(r['passes'],3)
            self.assertEqual(original,[path.read_bytes() for path in paths])
            self.assertEqual(len(list(Path(root).iterdir())),3)

    def test_rebuild_after_capture(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'review.npz'
            surface_fixture(path,2511)
            original=path.read_bytes()
            result=self.invoke('test-review',path,'metal')
            self.assertFalse(result['camera_started'])
            self.assertTrue(result['cached_comparison'] and result['camera_preserved'])
            self.assertTrue(result['failure_recovered'])
            self.assertEqual((result['a'],result['b']),('general','metal'))
            for slot in ('a','b'):
                cli=self.invoke('mesh',path,'--object',result[slot],'--dry-run')
                self.assertEqual(result['triangles_'+slot],cli['triangles'])
            self.assertNotEqual(result['triangles_a'],result['triangles_b'])
            self.assertEqual(path.read_bytes(),original)
            self.assertEqual([path],list(Path(root).iterdir()))

    def test_reopen_export_from_same_folder(self):
        def layout(mesh,*options):
            r=subprocess.run([EXE,'test-layout',mesh,'file',*options],cwd=HERE,capture_output=True,timeout=25)
            header=json.loads(r.stdout.split(b'\n',1)[0])
            self.assertEqual(r.returncode,0,header)
            self.assertFalse(header['camera_started'])
            return header
        with tempfile.TemporaryDirectory() as root:
            base=Path(root)/'Laser_20261230_140021_030405.npz'
            mesh=base.with_name(base.stem+'_mesh_145312_789123.ply')
            with mesh.open('wb') as out:
                out.write(b'ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\n'
                          b'element vertex 3\nproperty float x\nproperty float y\nproperty float z\n'
                          b'element face 1\nproperty list uchar int vertex_indices\nend_header\n')
                out.write(np.array([[0,0,285],[1,0,285],[0,1,285]],'<f4').tobytes())
                out.write(b'\x03'+np.arange(3,dtype='<i4').tobytes())
            self.assertFalse(layout(mesh)['base_available'])
            surface_fixture(base,2511)
            self.assertTrue(layout(mesh)['base_available'])
            renamed=mesh.with_name(base.stem+'_mesh_other.ply')
            shutil.copyfile(mesh,renamed)
            self.assertFalse(layout(renamed)['base_available'])
            report=mesh.with_suffix('.settings.json')
            settings=dict(format='inspire-review-1',samples=115000,frames=5,marker_model=0,
                          object='metal',grid_mm=.35,crop='part',support=1.5,surface='detail',
                          estimator='robust',confidence=.75,evidence='blue',recorded_depth=0,
                          repeat='off',largest_only=1)
            for value in (None,'{','{}',json.dumps(dict(settings,frames=7)),
                          json.dumps(dict(settings,grid_mm=-1)),json.dumps(dict(settings,object='unknown'))):
                if value is not None:report.write_text(value)
                data=layout(mesh,'reopen')
                self.assertFalse(data['settings_restored'])
                self.assertEqual(data['mesh_preset'],'general')
            report.write_text(json.dumps(settings))
            data=layout(mesh,'reopen')
            self.assertTrue(data['settings_restored'])
            self.assertEqual(data['mesh_preset'],'metal')

    def test_frame_presentation(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'rotation.npz'
            evidence_fixture(path)
            for args in (['--fallback'],[]):
                result=self.invoke('test-present',path,*args)
                self.assertFalse(result['camera_started'])
                self.assertEqual(result['flip_model'],not args)
                self.assertTrue(result['live_replay'])
                self.assertEqual(result['frames'],42)
                self.assertEqual(result['burst_frames'],18)
                self.assertGreater(result['rows'],40000)

    def test_fit_and_edge_on_profiles(self):
        # An exactly planar sheet has four axial views with zero projected
        # area. The viewer must show the profile without a fictitious depth.
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'flat.ply'
            with p.open('wb') as out:
                out.write(b'ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\n'
                          b'element vertex 4\nproperty float x\nproperty float y\nproperty float z\n'
                          b'element face 2\nproperty list uchar int vertex_indices\nend_header\n')
                out.write(np.array([[-18,-9,5],[18,-9,5],[18,9,5],[-18,9,5]],'<f4').tobytes())
                out.write(np.array([(3,[0,1,2]),(3,[0,2,3])],dtype=[('n','u1'),('v','3<i4')]).tobytes())
            for flags in [[],['--software']]:
                info=self.invoke('test-orbit',p,*flags)
                self.assertEqual(info['standard_views'],8)
                self.assertEqual(info['edge_profiles'],4)
                self.assertLess(info['pick_error_mm'],.005)

    def test_back_facing_triangles_in_software_viewer(self):
        # Two independent panels. Reverse winding must not make a surface
        # vanish when viewing a real, open scan from behind.
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'two-sided.ply'
            vertices=np.array([[-10,-12,20],[10,-12,20],[10,12,20],[-10,12,20],
                               [-10,12,40],[-10,-12,40]],'<f4')
            with p.open('wb') as stream:
                stream.write(b'ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\n'
                             b'element vertex 6\nproperty float x\nproperty float y\nproperty float z\n'
                             b'element face 4\nproperty list uchar int vertex_indices\nend_header\n')
                stream.write(vertices.tobytes())
                for face in [(0,1,2),(0,2,3),(0,4,3),(0,5,4)]:
                    stream.write(b'\x03'+np.array(face,'<i4').tobytes())
            d=self.invoke('test-orbit',p,'--software')
            self.assertTrue(d['mouse_checked'])
            self.assertEqual((d['frames'],d['mesh_frames'],d['hardware_frames']),(17,17,0))
            self.assertGreater(d['min_visible'],0)
            self.assertTrue(d['navigation_checked'])

    def test_repeat_support(self):
        with tempfile.TemporaryDirectory() as root:
            a,b=Path(root)/'first.npz',Path(root)/'second.npz'
            markers=np.array([[-37,21,300],[26,32,300],[-30,-28,300],[27,-22,300],[3,45,300]],'<f8')
            x,y=np.mgrid[-12:12:.15,-8:8:.15]
            points=np.stack((x,y,282+x*0),2).reshape(-1,3)
            def write(path,offsets,points):
                poses=np.tile(np.eye(3,4,dtype='<f4'),(len(offsets),1,1))
                poses[:,0,3]=offsets
                xyz=np.vstack([points-[o,0,0] for o in offsets]).astype('<f4')
                np.savez(path,xyz=xyz,poses=poses,lengths=np.full(len(offsets),len(points),'<i4'),markers=markers)
            def check(mode,*extra):
                result=self.invoke('mesh',a,'--dry-run','--surfels','--repeat',mode,*extra)
                self.assertEqual(result['mesh'],'')
                self.assertGreater(result['triangles'],0)
                self.assertEqual(result['repeat'],mode)
                return result
            # Dense samples and repeated frames from nearly one position are insufficient.
            write(a,[0,0,.5],points)
            self.assertIn('No repeated',self.invoke('mesh',a,'--repeat','views',ok=False)['error'])
            self.assertIn('Two passes',self.invoke('mesh',a,'--repeat','passes',ok=False)['error'])
            write(a,[0,30],points)
            views=check('views')
            self.assertGreater(views['retained_samples'],.98*views['input_samples'])
            write(b,[5],points[points[:,0]<0])
            passes=check('passes','--add',b)
            self.assertGreater(passes['retained_samples'],.5*passes['input_samples'])
            self.assertLess(passes['retained_samples'],.7*passes['input_samples'])
            self.invoke('mesh',a,'--add',a,'--repeat','passes',ok=False)

    def test_object_recipes_and_memory_reconstruction(self):
        import io
        catalog=self.invoke('objects')
        recipes=catalog['objects']
        self.assertEqual(catalog['feature_widths_mm'],[0,.30,.50,.80,1.20])
        self.assertEqual([r['id'] for r in recipes if r['scan_choice']],['general','small','multiple','large'])
        self.assertTrue(all(r['auto_surface']==r['scan_choice'] for r in recipes))
        self.assertEqual([r['id'] for r in recipes],['general','small','metal','dark','multiple','large'])
        dark=next(r for r in recipes if r['id']=='dark')
        self.assertEqual((dark['crop'],dark['spacing_mm'],dark['estimator']),('part',.20,'balanced'))
        self.assertTrue(dark['detail'] and dark['metal'])
        x,y=np.mgrid[-9:9:.12,-7:7:.12]
        vertices=np.stack((x,y,x*0+282),2).reshape(-1,3)
        dot=np.array([[-31,20,300],[32,24,300],[-23,-20,300],[33,-22,300],[0,-38,300]],'<f8')
        for i,recipe in enumerate(recipes):
            archive=io.BytesIO()
            np.savez(archive,xyz=vertices.astype('<f4'),markers=dot,lengths=np.array([len(vertices)],'<i4'),
                     poses=np.eye(3,4,dtype='<f4')[None],object=np.array([i],'<i4'))
            r=subprocess.run([EXE,'study','-'],input=archive.getvalue(),capture_output=True,timeout=20)
            header,_,data=r.stdout.partition(b'\n')
            result=json.loads(header)
            self.assertTrue(result['ok'],result)
            self.assertEqual(result['object'],recipe['id'])
            self.assertAlmostEqual(result['support'],recipe['support'])
            self.assertEqual(result['estimator'],recipe['estimator'])
            self.assertEqual(result['confidence'],recipe['confidence'])
            self.assertAlmostEqual(result['spacing_mm'],recipe['spacing_mm'])
            self.assertEqual(result['mesh'],'')
            self.assertEqual(len(data),4+12*(int.from_bytes(data[:4],'little')+result['triangles']))

    def test_moving_marker_replay(self):
        import struct
        with tempfile.TemporaryDirectory() as folder:
            file=Path(folder)/'sequence.bin'
            dots=np.array([[-36,22,300],[25,29,300],[-21,-31,300],[34,-26,300],[3,40,300],[19,14,300]])
            points=np.array([[i*.12,j*.12,280] for i in range(12) for j in range(10)])
            with file.open('wb') as out:
                out.write(b'IFV1')
                for i in range(90):
                    t=i*.05
                    c,s=np.cos(t*.13),np.sin(t*.13)
                    R=np.array([[c,0,s],[0,1,0],[-s,0,c]])
                    seen=dots[:2] if 30<=i<40 else dots
                    m=seen@R.T
                    if i%4==0:m=np.vstack([m,[5,19,370]])
                    out.write(struct.pack('<dII',t,len(m),len(points)))
                    out.write(m.astype('<f8').tobytes())
                    out.write((points@R.T).astype('<f4').tobytes())
            result=self.invoke('retrack',file,'--poses')
            self.assertEqual(len(result['trajectory']),result['accepted'])
            self.assertTrue(all(len(row)==14 for row in result['trajectory']))
            self.assertTrue(np.all(np.diff([row[0] for row in result['trajectory']])>0))
            self.assertEqual(result['id'],'')
            self.assertEqual(result['rejected'],10)
            self.assertEqual(result['accepted'],80)
            self.assertLess(result['plane_rms_mm'],.001)
            self.assertLess(result['marker_median_mm'],.001)
            pipe=subprocess.run([EXE,'retrack','-','--poses'],input=file.read_bytes(),capture_output=True,timeout=25)
            piped=json.loads(pipe.stdout)
            self.assertEqual(piped['trajectory'],result['trajectory'])
            self.assertEqual(piped['blue_cells'],result['blue_cells'])
            restored=Path(folder)/'reopened.npz'
            frames=np.array(result['trajectory'])
            blocks=np.frombuffer(file.read_bytes(),dtype='u1')
            pos=4
            points=[]
            while pos<len(blocks):
                t,n,k=struct.unpack_from('<dII',blocks,pos)
                pos+=16+24*n
                if t in frames[:,0]:
                    points.append(np.frombuffer(blocks,dtype='<f4',count=k*3,offset=pos).reshape(-1,3))
                pos+=12*k
            np.savez(restored,xyz=np.concatenate(points),lengths=np.asarray(list(map(len,points)),'<i4'),
                     markers=np.array(result['markers'],'<f8'),errors=frames[:,1].astype('<f8'),
                     poses=frames[:,2:].reshape(-1,3,4).astype('<f4'))
            reopened=self.invoke('coverage',restored)
            for key in ('observed_cells','red_cells','gold_cells','blue_cells'):
                self.assertEqual(result[key],reopened[key])
            views=Path(folder)/'sample_views.bin'
            views.write_bytes(file.read_bytes())
            replayed=self.invoke('coverage',views)
            self.assertEqual(replayed['frames'],result['accepted'])
            self.assertEqual(replayed['blue_cells'],result['blue_cells'])
            self.check_viewer(views)
            self.assertFalse(views.with_suffix('.npz').exists())
            self.invoke('coverage',file,ok=False)
            file.write_bytes(b'IFV1'+bytes(11))
            self.invoke('retrack',file,ok=False)

    def test_reject_non_capture(self):
        self.invoke('mesh',HERE/'README.md',ok=False)

    def test_sparse_nonplanar_recovery(self):
        import struct
        # The first five detections cannot register with the part. The
        # sustained run later in the file is nonplanar and starts after a gap.
        false_map=np.array([[0,0,285],[8,2,290],[5,11,275],[14,8,300],[14,18,270]])
        good=np.array([[-25,-31,300],[10,35,285],[45,10,316],[-31,7,262],[22,-35,295],[1,14,301]])
        data=bytearray(b'IFV1')
        for i in range(105):
            m=false_map if not i else good[:2] if i<50 or i>=93 else good+[.1*i,0,0]
            data.extend(struct.pack('<dII',.05*i,len(m),44))
            data.extend(m.astype('<f8').tobytes())
            data.extend(np.tile([0,0,280],(44,1)).astype('<f4').tobytes())
        r=subprocess.run([EXE,'retrack','-','--poses'],input=data,capture_output=True,timeout=12)
        result=json.loads(r.stdout)
        self.assertTrue(result['ok'],result)
        self.assertEqual(result['accepted'],43)
        self.assertFalse(result['flat'])
        self.assertTrue(np.allclose([row[0] for row in result['trajectory']],np.arange(50,93)*.05))

    def test_confidence_override(self):
        with tempfile.TemporaryDirectory() as folder:
            scan=Path(folder)/'part.npz'
            x,y=np.mgrid[-11:11:.14,-9:9:.14]
            a=np.stack((x,y,282+x*0),2).reshape(-1,3).astype('<f4')
            m=np.array([[-31,21,300],[-21,-20,300],[23,-22,300],[15,32,300],[32,1,300]],'<f8')
            np.savez(scan,xyz=a,poses=np.eye(3,4,dtype='<f4')[None],markers=m,
                     lengths=np.array([len(a)],'<i4'))
            common=['mesh',scan,'--dry-run','--object','metal']
            baseline=self.invoke(*common)
            self.assertEqual((baseline['estimator'],baseline['confidence']),('balanced',1))
            manual=self.invoke(*common,'--estimator','standard')
            self.assertEqual((manual['estimator'],manual['confidence']),('standard',0))
            for args in (['--confidence','.3','--estimator','balanced'],['--estimator','balanced','--confidence','.3']):
                self.assertEqual(self.invoke(*common,*args)['confidence'],.3)
            self.invoke(*common,'--confidence','1.1',ok=False)

    def test_table(self):
        self.invoke('test-table')

    def test_pose_stabilization(self):
        for scenario in range(7):
            for seed in (39,233):
                r=self.invoke('test-motion',str(seed),str(scenario))
                self.assertGreater(r['final']['views'],400)
                self.assertLess(r['final']['p95_mm'],r['before']['p95_mm'])

    def test_shared(self):
        self.invoke('test-share')

    def test_live_surface(self):
        r=self.invoke('test-live-surface')
        self.assertFalse(r['camera_started'])
        self.assertTrue(r['evidence_unchanged'])
        self.assertGreater(r['adjusted'],0)
        self.assertLessEqual(r['max_shift_mm'],.055001)
        self.assertLess(r['plane_rms_after_mm'],r['plane_rms_before_mm'])
        self.assertAlmostEqual(r['ridge_after_mm'],.11,delta=.01)
        self.assertAlmostEqual(r['ridge_after_mm'],r['ridge_before_mm'],delta=.005)

    @requires_calibration
    def test_dashboard(self):
        g=self.invoke('test-guide')
        self.assertTrue(g['guide'] and g['synthetic'])
        self.assertFalse(g['camera_started'])
        media=EXPORTS/'USB trials'/'metal-2204.bin'
        if not media.exists():self.skipTest('Requires the metal burst')
        r=self.invoke('test-guide',media,'--metal')
        self.assertEqual(r['part_frames'],r['processed'])
        self.assertEqual(r['tracking'],r['processed'])
        self.assertEqual(r['distance']['state'],'move_closer')
        self.assertLess(r['distance']['move_back_mm'],0)
        self.assertGreater(r['blue_cells'],0)
        self.assertGreaterEqual(r['first_blue_index'],3)
        self.assertEqual(r['display_points'],r['gold_cells']+r['blue_cells'])
        self.assertGreater(r['drawn_gold'],0)
        self.assertEqual(r['drawn_points'],r['drawn_blue']+r['drawn_gold'])
        self.assertLessEqual(r['drawn_points'],r['display_points'])

    @requires_calibration
    def test_dashboard_states(self):
        fixtures=HERE/'fixtures.local.json'
        names=json.loads(fixtures.read_text(encoding='utf-8-sig')) if fixtures.is_file() else {}
        p=EXPORTS/'Laser'/names.get('dashboard_stereo','dashboard_stereo.bin')
        if not p.is_file():self.skipTest('Requires the multi-part stereo recording')
        def replay(mode,n):
            return self.invoke('test-guide',p,'--take',str(n),'--state',mode,'--size','914','669')
        start=replay('preview',12)
        self.assertEqual(start['tracking'],0)
        self.assertGreater(start['display_points'],0)
        held=replay('recording',27)
        self.assertGreater(held['blue_cells'],0)
        self.assertGreater(held['drawn_blue'],0)
        self.assertGreater(held['view_sweep']['observed'],0)
        self.assertEqual(start['view_sweep']['observed'],0)
        for mode,phase in [('paused',3),('lost',2)]:
            with self.subTest(mode=mode):
                d=replay(mode,28)
                self.assertEqual(d['phase'],phase)
                self.assertEqual(d['display_points'],held['display_points'])
                for key in ('blue_cells','gold_cells','red_cells','tracking','view_sweep'):
                    self.assertEqual(d[key],held[key])

    def test_spaced_cloud(self):
        with tempfile.TemporaryDirectory() as folder:
            src=Path(folder)/'shape.npz'
            surface_fixture(src,22)
            for value in ['0','0.04','3','nan']:
                self.invoke('points',src,'--distance',value,'--dry-run',ok=False)
            a=self.invoke('points',src,'--distance','.5','--dry-run')
            b=self.invoke('points',src,'--distance','.1','--dry-run')
            self.assertEqual(a['cloud'],'')
            self.assertEqual(a['samples'],b['samples'])
            self.assertLess(a['points'],b['points'])
            self.assertLess(b['points'],b['eligible'])
            self.invoke('points',src,'--part','--keep-plate','--dry-run',ok=False)
            self.assertEqual([src],list(Path(folder).iterdir()))

    @requires_calibration
    def test_plate(self):
        report=self.invoke('test-plate')
        self.assertTrue(report['synthetic'])
        self.assertLess(report['worst_common_error_px'],.045)
        self.assertLess(report['worst_depth_rms_px'],.065)
        self.assertEqual(report['tested_laser_planes'],11)
        self.assertLess(report['worst_plane_rms_mm'],.001)

    @requires_calibration
    def test_target_centres(self):
        report=self.invoke('test-targets')
        self.assertTrue(report['synthetic'])
        self.assertLess(report['median_px'][1],report['median_px'][0])
        self.assertLess(report['p95_px'][1],report['p95_px'][0])

    def test_native_face_fit(self):
        from gauge_validation import drilled,native_measure
        p,truth,base=drilled(42)
        a=native_measure(EXE,p,'--nominal','10','11','12','--base','support')
        b=native_measure(EXE,p,'--nominal','111','456','59')
        read=lambda obj:[item['mm'] for item in obj['dimensions']]
        self.assertEqual(read(a),read(b))
        np.testing.assert_allclose(read(a),truth,atol=.05)
        self.assertFalse(a['underside_observed'])
        self.assertTrue(a['support_plane']['usable'])
        self.assertAlmostEqual(a['support_plane']['center_z_mm'],base,delta=.025)
        self.assertEqual(a['dimensions'][1]['kind'],'top to surrounding support')
        self.assertEqual([d['reference_mm'] for d in b['dimensions']],[59,111,456])
        self.assertTrue(all(min(d['patches'])>=15 for d in a['dimensions']))
        self.assertEqual(a['grid_trials'],9)
        for d in a['dimensions']:
            self.assertEqual(d['grid_fits'],9)
            self.assertLessEqual(d['grid_min_mm'],d['mm'])
            self.assertGreaterEqual(d['grid_max_mm'],d['mm'])
            self.assertAlmostEqual(d['grid_max_mm']-d['grid_min_mm'],d['grid_range_mm'],delta=.0011)
        for options in [dict(floor=False),dict(one_sided=True),dict(omit=(0,1)),dict(omit=(2,1)),dict(taper=.045)]:
            with self.subTest(**options):
                stream,_,_=drilled(42,**options)
                d=native_measure(EXE,stream,'--base','support')
                self.assertLess(len(d['dimensions']),3)
                self.assertFalse(any('reference_mm' in s for s in d['dimensions']))
        with self.assertRaises(ValueError):native_measure(EXE,p,'--nominal','1','2','nan')
        with self.assertRaises(ValueError):native_measure(EXE,p,'--base','none')

    def test_old_marker_pivot(self):
        from io import BytesIO
        from gauge_validation import native_measure
        center=np.array([30.,25.,315.])
        theta=.62
        c,s=np.cos(theta),np.sin(theta)
        basis=np.array([[1.,0,0],[0,c,s],[0,-s,c]])
        angles=np.arange(120)*np.pi/60.
        dots=np.c_[50*np.cos(angles[::10]),50*np.sin(angles[::10]),np.zeros(12)]
        source=dict(markers=(center+dots@basis.T).astype('<f8'),lengths=np.ones(len(angles),'<i4'),
                    xyz=np.broadcast_to(center,[len(angles),3]).astype('<f4'))
        poses=[]
        for x in angles:
            a,b=np.cos(x),np.sin(x)
            r=basis@np.array([[a,-b,0],[b,a,0],[0.,0,1]])@basis.T
            poses.append(np.c_[r,center-r@center])
        source['poses']=np.array(poses,'<f4')
        source['observations']=np.array([[x,*p] for x,r in zip(angles,poses)
                                        for p in (source['markers']-r[:,3])@r[:,:3]],'<f8')
        def recover(**changes):
            path=BytesIO()
            np.savez(path,**{**source,**changes})
            return native_measure(EXE,path,'--legacy-6mm')
        report=recover()
        self.assertEqual(report['marker_model'],'legacy_6mm_pivot')
        self.assertAlmostEqual(report['legacy_pivot_shift_mm'],9*s/center[2],delta=1.e-5)
        moved=source['poses'].copy()
        moved[55,0,3]+=.05
        with self.assertRaisesRegex(ValueError,'moved'):recover(poses=moved)
        with self.assertRaisesRegex(ValueError,'timed marker'):recover(observations=source['observations'][:10])
        for model in [1,2]:
            with self.assertRaisesRegex(ValueError,'already'):recover(marker_model=np.array([model],'<i4'))
        with self.assertRaisesRegex(ValueError,'axis'):recover(poses=source['poses'][[0]*120])

    @requires_calibration
    def test_agent_accuracy(self):
        import inspire
        from gauge_validation import drilled
        with patch.object(inspire,'ENGINE',EXE),tempfile.TemporaryDirectory() as folder:
            def probe(*args):
                return inspire.main(inspire.parser().parse_args(args))
            r=probe('accuracy')
            self.assertFalse(r['camera_started'])
            self.assertEqual(set(r['synthetic']),{'plate','targets','stripes'})
            with self.assertRaises(ValueError):probe('accuracy','--standard')
            with self.assertRaises(ValueError):probe('accuracy','--reference','latest')
            with self.assertRaises(ValueError):probe('accuracy','--second-reference','latest')
            p=Path(folder)/'block.npz'
            stream,truth,_=drilled(57)
            p.write_bytes(stream.getvalue())
            report=probe('block',str(p),'--base','support')
            self.assertEqual(report['method'],'faces')
            self.assertEqual(report['id'],'block')
            np.testing.assert_allclose([d['mm'] for d in report['dimensions']],truth,atol=.05)
            with self.assertRaises(ValueError):probe('block',str(p),'--method','legacy','--base','support')
            with self.assertRaises(ValueError):probe('block',str(p),'--refine-alignment')
            with self.assertRaises(ValueError):probe('block',str(p),'--feature-mm','.5')
            with self.assertRaises(ValueError):probe('block',str(p),'--reconstruct','metal','--feature-mm','.3','--fast')
            with self.assertRaises(ValueError):probe('mesh',str(p),'--refine-alignment')
            for option in ['--align-part','--align-upright','--detail','--fast','--refine-frames','--main']:
                with self.assertRaises(ValueError):probe('block',str(p),option)

    def test_detail_uses_measurements_and_preserves_topology(self):
        import io
        from offline_validation import simulated
        from study import geometry
        archive=io.BytesIO()
        _,distance=simulated(archive,'ring','matte',713)
        def trial(*args):
            r=subprocess.run([EXE,'study','-','--object','metal',*args],input=archive.getvalue(),
                             capture_output=True,timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
            header,_,payload=r.stdout.partition(b'\n')
            result=json.loads(header);self.assertTrue(result['ok'],result)
            return (*geometry(payload,result['triangles']),result)
        v,f,fast=trial('--fast')
        p,t,fine=trial()
        self.assertFalse(fast['detail'])
        self.assertTrue(fine['detail'])
        self.assertGreater(fine['detail_vertices'],len(v)*.7)
        np.testing.assert_array_equal(f,t)
        delta=np.linalg.norm(v-p,axis=1)
        self.assertLessEqual(delta.max(),.0951)
        self.assertAlmostEqual(fine['max_detail_shift_mm'],float(delta.max()),places=5)
        def normals(points):
            a,b,c=points[f].transpose(1,0,2)
            return np.cross(b-a,c-a)
        a,b=normals(v),normals(p)
        area=lambda n:np.linalg.norm(n,axis=1)
        self.assertTrue((area(b)>=.499*area(a)).all())
        self.assertTrue(((a*b).sum(1)>.939*area(a)*area(b)).all())
        self.assertLess(np.percentile(abs(distance(p)),90),np.percentile(abs(distance(v)),90))
        _,_,aligned=trial('--detail','--refine-frames')
        fit=aligned['frame_fit']
        self.assertTrue(fit['applied'])
        self.assertGreaterEqual(fit['check_regions'],6)
        self.assertLessEqual(fit['max_bound_mm'],.20)
        self.assertLess(fit['median_mm'][1],fit['median_mm'][0])
        self.assertLess(fit['p90_mm'][1],fit['p90_mm'][0])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'turn.npz'
            path.write_bytes(archive.getvalue())
            sweep=self.invoke('coverage',path)['view_sweep']
            self.assertEqual(sweep['seen'],list(range(24)))
            self.assertEqual(sweep['observed'],24)
            self.assertGreater(sweep['elevation_p90_deg']-sweep['elevation_p10_deg'],12)
            evidence_fixture(path,[0]*40,False)
            self.assertFalse(self.invoke('mesh',path,'--dry-run','--refine-frames')['frame_fit']['applied'])
            self.assertEqual(self.invoke('coverage',path)['view_sweep']['observed'],0)

    def test_marker_refit_correspondence_and_tracking_gaps(self):
        from io import BytesIO
        from offline_validation import simulated
        from study import geometry
        archive=BytesIO()
        _,distance=simulated(archive,'ring','matte',1067)
        archive.seek(0)
        with np.load(archive) as scan:data=dict(scan)
        poses=data['poses'].astype(float)
        rng=np.random.default_rng(1125)
        stamps=np.arange(len(poses),dtype='<f8')*.05+2.5
        dots=np.vstack([data['markers'],[[24,2,0],[-27,-4,0],[-6,36,0],[0,-30,0]]]).astype('<f8')
        obs=[]
        for i,p in enumerate(poses):
            raw=(dots-p[:,3])@p[:,:3]+rng.normal(0,.008,dots.shape)
            # Include rejected journal entries with plausible markers.
            if i%4==1:obs.extend([[stamps[i]-.01,*v] for v in raw+[.42,0,0]])
            obs.extend([[stamps[i],*v] for v in raw])
        data.update(markers=dots,frame_times=stamps,object=np.array([2],'<i4'),
                    marker_model=np.array([1],'<i4'),observations=np.array(obs,'<f8'))
        data['poses'][:,:,3]+=rng.normal(0,.08,(len(poses),3))
        def trial(*flags,ok=True):
            stream=BytesIO()
            np.savez(stream,**data)
            r=subprocess.run([EXE,'study','-','--object','metal',*flags],input=stream.getvalue(),
                             capture_output=True,timeout=25,creationflags=subprocess.CREATE_NO_WINDOW)
            head,_,payload=r.stdout.partition(b'\n')
            result=json.loads(head)
            self.assertEqual(result['ok'],ok,result)
            if not ok:return result['error']
            v,_=geometry(payload,result['triangles'])
            return result['frame_fit'],np.percentile(abs(distance(v)),[50,90])
        original,reference=trial()
        self.assertEqual(original['method'],'recorded')
        joint,error=trial('--refine-frames')
        self.assertEqual(joint['marker_candidates'],len(poses))
        self.assertIn(joint['method'],['markers','joint'])
        self.assertTrue((error<reference).all())
        self.assertLessEqual(joint['max_bound_mm'],.20)
        data['frame_times']=np.zeros_like(stamps)
        self.assertIn('timestamp',trial('--refine-frames',ok=False))
        # The same observations without an exact mapping must fail closed.
        del data['frame_times']
        gap,_=trial('--refine-frames')
        self.assertEqual(gap['marker_candidates'],0)
        self.assertEqual(gap['method'],'surface')
        data['observations']=data['observations'][np.isin(data['observations'][:,0],stamps)]
        exact,_=trial('--refine-frames')
        self.assertEqual(exact['marker_candidates'],len(poses))
        self.assertEqual(exact['median_mm'],joint['median_mm'])

    def test_shifted_part_checks(self):
        import inspire
        with patch.object(inspire,'ENGINE',EXE),tempfile.TemporaryDirectory() as folder:
            a=Path(folder)/'base.npz';b=Path(folder)/'shifted.npz'
            surface_fixture(a,3)
            surface_fixture(b,6,(1.15,-.55,.03),angle=3.)
            original=(a.read_bytes(),b.read_bytes())
            args=['--add',str(b),'--align-part']
            info=self.invoke('block',a,*args)
            item=info['surface_alignment'][0]
            self.assertTrue(item['applied'])
            self.assertAlmostEqual(item['angle_deg'],3.,delta=.02)
            self.assertGreater(item['supported_fraction'][1],.99)
            self.assertGreater(item['check_regions'],5)
            self.assertLess(item['median_mm'][1],.01)
            self.assertAlmostEqual(np.linalg.det(np.array(info['pass_to_base'][0])[:,:3]),1.,places=5)
            def probe(*args):
                return inspire.main(inspire.parser().parse_args(args))
            mesh=probe('mesh',str(a),'--dry-run',*args)
            self.assertEqual(mesh['surface_alignment'][0],item)
            report=probe('block',str(a),'--reconstruct','metal','--fast','--main',*args)
            self.assertFalse(report['in_memory_mesh']['detail'])
            self.assertTrue(report['in_memory_mesh']['main_only'])
            main=probe('mesh',str(a),'--object','metal','--dry-run','--fast','--main',*args)
            self.assertEqual(main['components'],1)
            self.assertTrue(main['main_only'])
            self.assertEqual(main['triangles'],report['in_memory_mesh']['triangles'])
            self.assertEqual(report['surface_alignment'][0],item)
            self.assertEqual((a.read_bytes(),b.read_bytes()),original)
            self.invoke('mesh',a,'--dry-run','--align-part',ok=False)
            self.invoke('mesh',a,'--dry-run','--refine-alignment',*args,ok=False)
            self.invoke('block',a,'--detail',ok=False)
            surface_fixture(b,6)
            self.assertFalse(self.invoke('block',a,*args)['surface_alignment'][0]['applied'])
            surface_fixture(b,6,(.04,.17,.7),angle=.4)
            self.assertIn('tilt',self.invoke('block',a,*args,ok=False)['error'])
            surface_fixture(a,3,flat=True)
            surface_fixture(b,6,(.32,.14,.03),angle=.5,flat=True)
            self.invoke('block',a,*args,ok=False)
            self.assertEqual(set(Path(folder).iterdir()),{a,b})

    def test_repositioned_upright_requires_a_unique_match(self):
        import inspire
        with patch.object(inspire,'ENGINE',EXE),tempfile.TemporaryDirectory() as folder:
            a=Path(folder)/'first.npz';b=Path(folder)/'second.npz'
            args=['--align-upright','--add',str(b)]
            upright_fixture(a,22)
            upright_fixture(b,45,(10.,7.,.04),112)
            # A different setup leaves a low shelf within the 1.35 mm
            # support search after relocation. Never use that second datum.
            with np.load(b) as archive:data={k:archive[k] for k in archive.files}
            u,v=np.mgrid[-48:49:.45,-48:49:.45]
            shelf=np.stack((u,v,308.96+0*u),axis=2).reshape(-1,3)
            pose=data['poses'][-1]
            extra=((shelf-pose[:,3])@pose[:,:3]).astype('<f4')
            data['xyz']=np.vstack([data['xyz'],extra]);data['lengths'][-1]+=len(extra)
            np.savez(b,**data)
            report=inspire.main(inspire.parser().parse_args(['block',str(a),'--base','support',*args]))
            fit=report['surface_alignment'][0]
            self.assertEqual(fit['mode'],'upright')
            self.assertTrue(fit['applied'])
            self.assertAlmostEqual(fit['angle_deg'],112.,delta=.02)
            self.assertGreaterEqual(fit['candidates'],2)
            self.assertGreater(fit['supported_fraction'][1],.95)
            self.assertGreater(fit['shared_sites'],100)
            self.assertLess(fit['shared_median_mm'][0],fit['shared_median_mm'][1])
            self.assertFalse(report['support_plane']['usable'])
            self.assertEqual(report['support_plane']['candidate_patches'],0)
            with self.assertRaises(ValueError):
                inspire.main(inspire.parser().parse_args(['mesh',str(a),'--dry-run','--align-part',*args]))
            self.invoke('mesh',a,'--dry-run','--align-upright',ok=False)
            self.invoke('block',a,'--align-part',*args,ok=False)
            upright_fixture(b,11,(10.,7.,.04),28,size=1.1)
            self.invoke('block',a,*args,ok=False)
            surface_fixture(a,239)
            surface_fixture(b,45,(10.,7.,.01),64)
            self.assertIn('orientations',self.invoke('block',a,*args,ok=False)['error'])
            self.assertEqual(set(Path(folder).iterdir()),{a,b})

    def test_optional_rigid_surface_alignment(self):
        with tempfile.TemporaryDirectory() as folder:
            a=Path(folder)/'base.npz';b=Path(folder)/'pass.npz'
            surface_fixture(a,3)
            surface_fixture(b,0,(.13,-.052,.039),angle=.13)
            self.invoke('block',a,'--refine-alignment',ok=False)
            self.invoke('block',a,'--add',a,ok=False)
            original=self.invoke('block',a,'--add',b)
            self.assertEqual(original['surface_alignment'],[])
            np.testing.assert_allclose(original['pass_to_base'][0],np.eye(3,4),atol=1.e-7)
            args=['--refine-alignment','--add',b]
            def check():
                return self.invoke('block',a,*args)['surface_alignment'][0]
            item=check()
            self.assertTrue(item['applied'])
            self.assertGreater(item['check_sites'],500)
            self.assertAlmostEqual(item['angle_deg'],.13,delta=.01)
            self.assertAlmostEqual(item['shift_mm'],.145,delta=.01)
            for key in ['median_mm','p90_mm']:
                self.assertLess(item[key][1],item[key][0]*.2)
            mesh=self.invoke('mesh',a,'--cut','--surfels','--dry-run',*args)
            self.assertEqual(mesh['surface_alignment'][0],item)
            surface_fixture(b,0)
            self.assertFalse(check()['applied'])
            surface_fixture(b,0,(.48,-.192,.144),angle=.48)
            self.assertFalse(check()['applied'])
            surface_fixture(a,3,flat=True)
            surface_fixture(b,0,(.13,-.052,.039),angle=.13,flat=True)
            self.assertFalse(check()['applied'])

    @requires_calibration
    def test_laser_steps_and_faint_returns(self):
        report=self.invoke('test-stripes')
        self.assertTrue(report['synthetic'])
        faint=report['faint']
        self.assertEqual(faint['reference_pixels'],(2048-4)*(1280-2))
        self.assertGreater(faint['unchanged_samples'],30000)
        self.assertEqual(faint['extra_in_noise'],0)
        self.assertGreater(faint['added']['samples'],10000)
        self.assertLess(faint['added']['p95_mm'],.34)
        mixed=report['mixed']
        self.assertGreater(mixed['unchanged_samples'],10000)
        self.assertGreater(mixed['sensitive'],10000)
        self.assertGreater(mixed['faint'],1000)
        self.assertEqual(mixed['noise_samples'],0)
        self.assertEqual(mixed['added']['samples'],mixed['sensitive']+mixed['faint'])
        self.assertLess(mixed['added']['p95_mm'],.35)
        for mode in ('standard','metal'):
            old=report[mode]['original']
            new=report[mode]['refined']
            self.assertEqual(old['samples'],new['samples'])
            self.assertGreater(new['samples'],100000)
            for key in ('median_mm','p95_mm','edge_p95_mm','interior_p95_mm'):
                self.assertLess(new[key],old[key])

    @requires_calibration
    def test_mixed_finish_turn(self):
        from optical_validation import measure
        r=measure(EXE,0,45,'mixed',240)
        direct,metal,auto=(r[m]['surface'] for m in ('original','metal_detector','refined'))
        coverage=auto['all']['within_015_pct']
        self.assertGreater(coverage,direct['all']['within_015_pct']+20)
        self.assertGreater(coverage,metal['all']['within_015_pct']-1)
        self.assertLess(auto['all']['p95_mm'],.12)
        self.assertLess(auto['obstructed_bore_sites'],.002*auto['bore_sites'])
        self.assertLess(max(map(abs,r['refined']['mesh_error_mm'])),.05)

    @requires_calibration
    def test_optical_turn(self):
        from optical_validation import measure,summary
        r=measure(EXE,309,32,'metal')
        self.assertGreater(r['extra_before_sampling'],10000)
        self.assertGreater(r['corrected'],1000)
        # The 32 degree view barely sees one wall. Use the whole triangle
        # surface as a check independent of the block dimension fitter.
        a,b=r['strong_only']['surface'],r['refined']['surface']
        self.assertGreater(b['all']['within_015_pct'],a['all']['within_015_pct']+8)
        self.assertLess(b['all']['p95_mm'],a['all']['p95_mm'])
        self.assertGreater(b['bore_sites'],5000)
        self.assertLess(b['obstructed_bore_sites'],.002*b['bore_sites'])
        self.assertLess(max(map(abs,r['refined']['mesh_error_mm'])),.05)
        self.assertEqual(summary([r])['surface']['refined']['turns'],1)

    @requires_calibration
    def test_profile_validation(self):
        # Keep test profiles in an isolated directory. No camera access.
        with tempfile.TemporaryDirectory() as root,patch.dict(os.environ,{'LOCALAPPDATA':root}):
            profile=Path(root)/'Inspire Fusion'/'plate-profile.json'
            profile.parent.mkdir(parents=True,exist_ok=True)
            data=dict(source=str(zlib.crc32((HERE/'calibration.json').read_bytes())),
                      id='012_345',scale=1.001,bias=[0.05]*11)
            profile.write_text(json.dumps(data))
            result=self.invoke('check')
            self.assertEqual(result['profile'],data['id'])
            self.assertAlmostEqual(result['scale'],data['scale'])
            profile.write_text(json.dumps({**data,'common_px':.05}))
            self.assertEqual(self.invoke('check')['profile'],data['id'])
            for changes in [dict(source='wrong'),dict(scale=1.05),dict(common_px=.46),dict(bias=[0.]*10),dict(bias=[1.]*11)]:
                profile.write_text(json.dumps({**data,**changes}))
                self.invoke('check',ok=False)
            profile.unlink()
            self.assertEqual(self.invoke('check')['profile'],'factory')

    @requires_calibration
    def test_plate_rejects_ordinary_scans(self):
        files=list((EXPORTS/'USB trials').glob('*.bin'))
        if not files:self.skipTest('No local test bursts')
        for p in files:
            if p.name in ('laser-trial.bin','alternate-trial.bin','metal-2204.bin'):
                self.assertEqual(self.invoke('replay',p,'--plate')['plate_frames'],0)

    def test_height_from_the_opposite_side(self):
        # The true underside is 0.4 mm below the raised marker discs.
        with tempfile.TemporaryDirectory() as folder:
            d=Path(folder)
            x,y=np.mgrid[-12:12:.20,-9:9:.20]
            points=np.vstack([np.stack((x,y,x*0+282),2).reshape(-1,3),
                              np.stack((x,x*0-9,291+y),2).reshape(-1,3),
                              np.stack((x,x*0+9,291+y),2).reshape(-1,3),
                              np.stack((x*0-12, .75*x,291+y),2).reshape(-1,3),
                              np.stack((x*0+12, .75*x,291+y),2).reshape(-1,3)])
            markers=np.array([[-25,23,300],[23,25,300],[-30,-28,300],[27,-22,300]],'<f8')
            for name in ['top','bottom']:
                np.savez(d/(name+'.npz'),xyz=points.astype('<f4'),poses=np.eye(3,4,dtype='<f4')[None],
                         lengths=np.array([len(points)],'<i4'),markers=markers)
            xyz=np.array([[-10,-9,285],[8,-9,289],[-9,9,293],[11,9,298]])
            np.savetxt(d/'a.xyz',xyz)
            np.savetxt(d/'b.xyz',xyz*[1,-1,-1]+[0,0,582.4])
            opts=['--add',d/'bottom.npz','--picks',d/'a.xyz',d/'b.xyz']
            def height(report):
                return next(d['mm'] for d in report['dimensions'] if d['kind'].startswith('top to '))
            path=d/'top.npz'
            self.assertFalse(self.invoke('block',path,'--base','underside')['underside_observed'])
            initial=self.invoke('block',path)
            self.assertAlmostEqual(height(initial),18,delta=.002)
            self.assertFalse(initial['underside_observed'])
            for method in [[],['--reconstruct','metal','--base','underside']]:
                measured=self.invoke('block',path,*opts,*method)
                self.assertTrue(measured['underside_observed'])
                self.assertAlmostEqual(height(measured),18.4,delta=.02)
                if method:
                    self.assertEqual(measured['point_check'],'within_0.05_mm')
                    self.assertEqual(len(measured['dimensions']),3)
                    sides=iter(d['mm'] for d in raw if not d['kind'].startswith('top to '))
                    for dim in measured['dimensions']:
                        expected=18.4 if dim['kind'].startswith('top to ') else next(sides)
                        self.assertAlmostEqual(expected,dim['registered_points_mm'],delta=.001)
                        self.assertAlmostEqual(dim['mm']-dim['registered_points_mm'],
                                               dim['mesh_minus_points_mm'],delta=.0011)
                else:
                    self.assertNotIn('point_check',measured)
                    raw=measured['dimensions']
            self.assertAlmostEqual(height(self.invoke('block',path,*opts,'--base','markers')),18,delta=.002)
            # A same-side landmark pass must never turn plate returns into
            # evidence for the underside, even when it overlaps perfectly.
            np.savetxt(d/'b.xyz',xyz)
            same=self.invoke('block',path,*opts,'--base','underside')
            self.assertFalse(same['underside_observed'])
            self.assertEqual(len(same['dimensions']),2)

    def test_flipped_pass(self):
        # Two views of an 18 mm high test piece. The original sees its top
        # and sides, and only the other view can contribute the bottom.
        with tempfile.TemporaryDirectory() as d:
            d=Path(d)
            x,y=np.mgrid[-12:12:.20,-9:9:.20]
            points=np.vstack([np.stack((x,y,x*0+282),2).reshape(-1,3),
                              np.stack((x,x*0-9,291+y),2).reshape(-1,3),
                              np.stack((x,x*0+9,291+y),2).reshape(-1,3)])
            markers=np.array([[-25,23,300],[23,25,300],[-30,-28,300],[27,-22,300]],'<f8')
            for name in ['top','bottom']:
                np.savez(d/(name+'.npz'),xyz=points.astype('<f4'),poses=np.eye(3,4,dtype='<f4')[None],
                         lengths=np.array([len(points)],'<i4'),markers=markers)
            xyz=np.array([[-10,-9,285],[8,-9,289],[-9,9,293],[11,9,298]])
            np.savetxt(d/'a.xyz',xyz)
            np.savetxt(d/'b.xyz',xyz*[1,-1,-1]+[0,0,582])
            args=['mesh',d/'top.npz','--surfels','--picks',d/'a.xyz',d/'b.xyz','--add',d/'bottom.npz']
            if shutil.disk_usage(HERE).free<100_010_000_000:
                if shutil.disk_usage(HERE).free<100_000_000_000:
                    self.assertIn('100 GB',self.invoke(*args,ok=False)['error'])
                r=subprocess.run([EXE,'study',*args[1:]],capture_output=True,timeout=25)
                header,_,data=r.stdout.partition(b'\n')
                info=json.loads(header)
                self.assertTrue(info['ok'],info)
                vertices=np.frombuffer(data,'<f4',3*int.from_bytes(data[:4],'little'),4).reshape(-1,3)
            else:
                info=self.invoke(*args)
                mesh=Path(info['mesh'])
                self.assertEqual(mesh.parent,EXPORTS/'Laser')
                self.assertTrue(mesh.name.startswith('top_mesh_'))
                self.addCleanup(mesh.unlink)
                with mesh.open('rb') as f:
                    for line in f:
                        if line.startswith(b'element vertex'):n=int(line.split()[-1])
                        if line.startswith(b'end_header'):break
                    vertices=np.fromfile(f,'<f4',3*n).reshape(-1,3)
                self.check_viewer(mesh)
            self.assertLess(info['alignment_rms_mm'],.001)
            middle=vertices[np.max(abs(vertices[:,:2]),axis=1)<5,2]
            self.assertAlmostEqual(middle.max(),300,delta=.1)
            self.assertAlmostEqual(middle.min(),282,delta=.1)
            np.savetxt(d/'b.xyz',xyz*2)
            self.invoke(*args,ok=False)

    @requires_calibration
    def test_recovery_against_recorded_burst(self):
        p=EXPORTS/'USB trials'/'metal-2204.bin'
        if not p.is_file():self.skipTest('Requires the metal diagnostic recording')
        before=self.invoke('replay',p,'--metal')
        after=self.invoke('replay',p,'--metal','--recover-faint')
        self.assertEqual(before['markers'],after['markers'])
        self.assertEqual(before['processed'],after['processed'])
        self.assertFalse(before['faint_recovery'])
        self.assertTrue(after['faint_recovery'])
        self.assertGreater(after['extra_before_sampling'],0)
        self.assertEqual(after['samples']-before['samples'],after['extra_before_sampling'])
        limited=self.invoke('replay',p,'--metal','--recover-faint','--part-budget')
        self.assertEqual(limited['extra_before_sampling'],after['extra_before_sampling'])
        self.assertLessEqual(limited['samples'],limited['processed']*1550)
        self.assertGreater(limited['part_priority_frames'],0)
        for flags in ([],['--metal','--original-stripes'],['--metal','--plate']):
            self.invoke('replay',p,'--recover-faint',*flags,ok=False)

    @requires_calibration
    def test_replay(self):
        trials=EXPORTS/'USB trials'
        for source in ['laser-trial.bin','alternate-trial.bin']:
            p=trials/source
            if not p.is_file():self.skipTest('Requires local stereo bursts')
            serial=self.invoke('replay',p,'serial')
            parallel=self.invoke('replay',p)
            self.assertEqual(parallel['peak_lines'],11)
            self.assertGreater(parallel['samples'],0)
            for key in ('processed','peak_lines','markers','samples'):
                self.assertEqual(serial[key],parallel[key])


if __name__=='__main__':unittest.main()
