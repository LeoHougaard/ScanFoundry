# SPDX-License-Identifier: AGPL-3.0-or-later
"""Agent interface for Scan. One JSON object on stdout."""
import argparse
import json
import os
import sys
import subprocess
import time
from pathlib import Path
from session_control import status,command,read_json,STATE
from native_engine import HERE,ENGINE,open_window

DIRECT=HERE.parent/'Exports'/'Inspire Fusion'/'Laser'


def offline(*args):
    """Run one noninteractive check, with no device or desktop session."""
    if args[0] not in {'block','points','test-plate','test-targets','test-stripes','test-object'}:
        raise ValueError('Expected an offline accuracy command.')
    r=subprocess.run([ENGINE,*map(str,args)],capture_output=True,timeout=360 if args[0]=='test-object' else 180,
                     creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    if not r.stdout:raise RuntimeError('Accuracy check stopped before reporting a result.')
    report=json.loads(r.stdout)
    if r.returncode or not report.get('ok'):raise RuntimeError(report.get('error','Accuracy check failed.'))
    return report


def find(value):
    if value=='latest':
        p=max(DIRECT.glob('Laser_*.npz'),key=lambda x:x.stat().st_mtime,default=None)
    elif Path(value).is_file():
        p=Path(value).resolve()
    else:
        p=DIRECT/(Path(value).stem+'.npz')
    if not p or not p.is_file() or p.suffix.lower()!='.npz':raise ValueError("No matching laser capture.")
    return p


def native_source(value):
    if str(value).endswith('_views.bin'):
        p=Path(value)
        if not p.is_file() and p.name==value:p=DIRECT/p
        return p.resolve(strict=True)
    return find(value)


def describe(p):
    cloud,report=p.with_suffix('.ply'),p.with_suffix('.json')
    sizes={}
    for path in (p,cloud,report):
        try:sizes[path.suffix[1:]]=path.stat().st_size
        except FileNotFoundError:pass
    return dict(id=p.stem,scan=str(p),cloud=str(cloud),cloud_kind="registered_returns",report=str(report),stats=read_json(report),
                capture_bytes=sum(sizes.values()),file_bytes=sizes)


def inspect_capture(p):
    import numpy as np
    with np.load(p,allow_pickle=False) as d:
        poses=d['poses']
        lengths=d['lengths']
        m=d['markers']
        if len(poses)!=len(lengths) or int(lengths.sum())!=len(d['xyz']):
            raise ValueError('Inconsistent capture arrays.')
    rotations=poses[:,:,:3]
    delta=rotations[1:]@rotations[:-1].transpose(0,2,1)
    angle=lambda r:np.degrees(np.arccos(np.clip((np.trace(r,axis1=1,axis2=2)-1)/2,-1,1)))
    center=m.mean(0)
    normal=np.linalg.svd(m-center,full_matrices=False)[2][-1]
    signed=(m-center)@normal
    maxangle=float(angle(rotations).max())
    info=describe(p)
    gap=None
    warning='Little rotation. A stationary pass captures separated stripes.' if maxangle<3 else None
    if info['stats'].get('table_refined'):
        x=np.eye(3)[np.argmin(abs(normal))]
        x-=x.dot(normal)*normal
        rays=rotations@x
        a=np.sort(np.degrees(np.arctan2(rays@np.cross(normal,x),rays@x)))
        gap=round(float(np.diff(np.r_[a,a[0]+360]).max()),2)
        if gap>10:warning=f'No accepted turntable views across {gap} degrees. Check marker visibility.'
    return dict(**info,max_rotation_from_start_deg=round(maxangle,2),largest_turntable_gap_deg=gap,
        max_step_deg=round(float(angle(delta).max(initial=0)),2),
        marker_plane_p95_mm=round(float(np.percentile(abs(signed),95)),4),
        median_points_per_frame=int(np.median(lengths)),
        warning=warning)


class Parser(argparse.ArgumentParser):
    def error(self,message):
        raise ValueError(message)


def parser():
    objects=['general','small','metal','dark','multiple','large']
    cli=Parser(description=__doc__,allow_abbrev=False)
    sub=cli.add_subparsers(dest='cmd',required=True)
    for name in ('status','list','check','calibration','objects','version'):sub.add_parser(name)
    desktop=sub.add_parser('open',help='Open or focus Scan without activating the camera.')
    desktop.add_argument('file',nargs='?',help='Optional NPZ, PLY, _views.bin or latest recording.')
    desktop.add_argument('--mesh',action='store_true',help='Build a mesh preview from the recording in memory.')
    sub.add_parser('calibrate',help='Open the guided plate check. The scanner stays off until Begin.')
    shot=sub.add_parser('snapshot')
    shot.add_argument('--session')
    shot.add_argument('--dashboard',action='store_true',help='Include live 3D coverage and distance beside the camera')
    for name in ('record','resume','pause','stop'):
        sub.add_parser(name).add_argument('--session')
    for name in ('scan','start'):
        c=sub.add_parser(name,help='Foreground capture' if name=='scan' else 'Background capture')
        c.add_argument('--seconds',type=int,default=15 if name=='scan' else 120)
        c.add_argument('--preset',choices=['parallel','alternate'],default='parallel')
        c.add_argument('--turntable',action='store_true',help='Fixed scanner and rigid rotating marker plate')
        c.add_argument('--object',choices=objects)
        c.add_argument('--replay-data',action='store_true',help='Also retain diagnostic stereo packets and unregistered frames locally')
        if name=='scan':
            c.add_argument('--measure-only',action='store_true',help='Measure the block in RAM, returning JSON without saving the scan or mesh')
        detector=c.add_mutually_exclusive_group()
        detector.add_argument('--auto-surface',action='store_true',help='Adapt to mixed returns in each stereo pair (default except metal and dark presets)')
        detector.add_argument('--metal',action='store_true',help='Force the legacy low-signal detector')
        detector.add_argument('--standard',action='store_true',help='Use only the original high-contrast detector')
        c.add_argument('--near',type=int,default=200)
        c.add_argument('--far',type=int,default=400)
        c.add_argument('--roi',nargs=4,type=int,metavar=('LEFT','TOP','RIGHT','BOTTOM'))
        c.add_argument('--preview',action='store_true',help='Wait for record command before retaining frames')
    sub.add_parser('inspect').add_argument('scan',default='latest',nargs='?')
    sub.add_parser('coverage').add_argument('scan',default='latest',nargs='?')
    points=sub.add_parser('points',help='Fuse points with minimum spacing into a new binary PLY')
    points.add_argument('scan',default='latest',nargs='?')
    points.add_argument('--distance',type=float,default=.5,help='Minimum distance between output points in millimetres (0.05 to 2)')
    points.add_argument('--dry-run',action='store_true')
    points.add_argument('--evidence',choices=['adaptive','blue','all'],help='Choose the same evidence filter as the mesher')
    points.add_argument('--keep-plate',action='store_true')
    points.add_argument('--part',action='store_true',help='Keep the main footprint above the marker plate')
    replay=sub.add_parser('retrack',help='Reprocess recorded marker observations offline')
    replay.add_argument('views',type=Path)
    output=replay.add_mutually_exclusive_group()
    output.add_argument('--save',action='store_true')
    output.add_argument('--poses',action='store_true',help='Include the time, marker fit and 3 by 4 transform per tracked frame')
    block=sub.add_parser('block',help='Check a rectangular test piece without exporting a mesh')
    block.add_argument('scan',default='latest',nargs='?')
    block.add_argument('--nominal',type=float,nargs=3,default=[25,50,75])
    block.add_argument('--radius',type=float,default=62)
    block.add_argument('--add',action='append',default=[],help='Combine another pass of the same part on the same plate')
    block.add_argument('--picks',nargs=2,metavar=('BASE_XYZ','PASS_XYZ'),help='Fit landmarks for one reversed pass')
    block.add_argument('--refine-alignment',action='store_true',help='Try rigid surface alignment after matching the markers')
    block.add_argument('--main',action='store_true',help='Check just the largest connected surface with --reconstruct')
    block.add_argument('--legacy-6mm',action='store_true',help='Correct the pivot for older fixed-turntable NPZ files with 6 mm markers')
    block.add_argument('--method',choices=['faces','legacy'],default='faces',help='Area-balanced flat faces or the original all-point fit')
    block.add_argument('--base',choices=['auto','support','markers','underside'],default='auto',
                       help='Automatic priority is a measured underside, then surrounding support, then assumed flush markers')
    source=block.add_mutually_exclusive_group()
    source.add_argument('--mesh',type=Path,help='Fit an exported mesh in this base scan coordinate system')
    source.add_argument('--reconstruct',choices=objects,metavar='PRESET',
                        help='Fit a new in-memory native mesh, for example --reconstruct metal')
    accuracy=sub.add_parser('accuracy',help='Offline checks of the laser, marker and plate algorithms. Does not start the scanner.')
    recorded=accuracy.add_mutually_exclusive_group()
    recorded.add_argument('--stereo',type=Path,help='Short stereo burst, optionally with a separate reference scan')
    recorded.add_argument('--journals',type=Path,nargs='+',help='Saved *_stereo.bin files with companion view journals and scan metadata')
    accuracy.add_argument('--reference',help='Separate fixed-turntable scan of the same part in the same position on the marker plate')
    accuracy.add_argument('--second-reference',help='Another independent scan to check gaps in the first metal reference')
    accuracy.add_argument('--standard',action='store_true',help='Use standard detection for --stereo with --reference. Default is metal.')
    accuracy.add_argument('--simulate',choices=['metal','matte','mixed','solid'],help='Simulate a turn. Mixed compares bright-only, Metal and automatic detection on the same part.')
    accuracy.add_argument('--surface-study',action='store_true',help='Compare automatic fitting with three fixed widths on four synthetic scans in memory.')
    accuracy.add_argument('--angle',type=float,help='Simulation view angle from the plate normal, 22 to 65 degrees')
    accuracy.add_argument('--frames',type=int,help='Simulation frames in a turn, 180 to 1500')
    accuracy.add_argument('--seed',type=int,help='Simulation seed. Zero uses the 25 x 50 x 75 mm reference. Other seeds vary its size.')
    mesh=sub.add_parser('mesh')
    mesh.add_argument('scan',default='latest',nargs='?')
    mesh.add_argument('--object',choices=objects)
    mesh.add_argument('--evidence',choices=['adaptive','blue','all'],help='Use supported detail, only blue cells, or all returns in the crop')
    mesh.add_argument('--rays',action='store_true',help='Integrate camera rays directly without fitting local surface planes')
    mesh.add_argument('--full-scene',action='store_true',help='Disable automatic plate removal and manual crops')
    mesh.add_argument('--confidence',type=float,help='Blend per-frame reliability into local plane weights (0 to 1)')
    mesh.add_argument('--estimator',choices=['standard','robust','incidence','balanced'],help='Local plane estimator')
    mesh.add_argument('--dry-run',action='store_true',help='Reconstruct in memory and return mesh diagnostics without exporting')
    mesh.add_argument('--pitch',type=float)
    mesh.add_argument('--support',type=float)
    mesh.add_argument('--repeat',choices=['off','views','passes'],default='off',
                      help='Require a second view at least 2 degrees away or a separate aligned capture per 0.40 mm cell')
    mesh.add_argument('--add',action='append',default=[],help='Additional pass of the same part. Keep placement unchanged for marker alignment.')
    mesh.add_argument('--refine-alignment',action='store_true',help='Try rigid surface alignment and keep it only when reserved areas agree better')
    mesh.add_argument('--legacy-6mm',action='store_true',help='Correct the pivot for older fixed-turntable NPZ files with 6 mm markers')
    mesh.add_argument('--part',action='store_true',help='Keep the dominant connected footprint above the plate')
    mesh.add_argument('--picks',nargs=2,metavar=('BASE_XYZ','PASS_XYZ'),help='Use ordered part landmarks for one repositioned pass')
    mesh.add_argument('--main',action='store_true',help='Export only the largest connected surface')
    mesh.add_argument('--share',action='store_true',help='Queue native mesh in the next idle desktop window')
    for command in (block,mesh,points):
        command.add_argument('--recorded-depth',action='store_true',
                             help='Skip the stereo marker and range checks to compare the original depth estimates')
    for command in (block,mesh):
        command.add_argument('--precision',action='store_true',help='Refine mesh depth using repeated observations from different angles')
        command.add_argument('--feature-mm',type=float,choices=[0,.3,.5,.8,1.2],
                             help='Smallest detail width to target in mm. 0 uses Auto. Requires supported multi-view data.')
        command.add_argument('--align-part',action='store_true',help='Verify a small shift of an upright part on the same plate with --add')
        command.add_argument('--align-upright',action='store_true',help='Search for a new position and rotation of a single upright part on the same plate')
        command.add_argument('--detail',action='store_true',help='Check stereo ranges across views and fit vertices to the measurements')
        command.add_argument('--fast',action='store_true',help='Skip multi-view depth and the final vertex fit')
        command.add_argument('--refine-frames',action='store_true',help='Try small rigid frame corrections and check them on reserved patches')
    for key in ('cut','small','largest','smooth','surfels'):mesh.add_argument('--'+key,action='store_true')
    return cli


def quality_options(a):
    if a.align_part or a.align_upright:
        if not a.add:raise ValueError('Part alignment requires --add.')
        if a.picks or a.refine_alignment or (a.align_part and a.align_upright):
            raise ValueError('Choose one alignment method for the additional passes.')
    if a.detail and a.fast:raise ValueError('Choose either --detail or --fast.')
    if a.precision and (a.fast or a.recorded_depth or (a.cmd=='mesh' and (a.rays or a.evidence=='all'))):
        raise ValueError('Precision requires surface fitting with multi-view depth and Adaptive or Blue evidence.')
    if a.feature_mm and (a.fast or a.recorded_depth):
        raise ValueError('A feature width requires Fine detail with multi-view depth.')
    if a.precision or a.detail or a.fast or a.refine_frames or a.recorded_depth or a.feature_mm:
        if a.cmd=='block' and (not a.reconstruct or a.method!='faces'):
            raise ValueError('Use --reconstruct with the native face check for surface settings.')
        if a.cmd=='mesh' and (a.smooth or a.largest):
            raise ValueError('Surface settings require native meshing. Omit --smooth and --largest.')
    flags=['--'+k.replace('_','-') for k in ('align_part','align_upright','detail','precision','fast','refine_frames','recorded_depth') if getattr(a,k)]
    if a.feature_mm:flags.extend(['--feature-mm',str(a.feature_mm)])
    return flags


def main(a):
    if a.cmd=='open':
        if not a.file:
            if a.mesh:raise ValueError('Specify a recording to preview, for example open latest --mesh.')
            return open_window('open')
        path=Path(a.file)
        if path.suffix=='.ply':
            if a.mesh:raise ValueError('Mesh preview requires a recording. Open a PLY without --mesh.')
            path=path.resolve(strict=True)
        else:path=native_source(a.file)
        return open_window('view',path,*(['--mesh'] if a.mesh else []))
    if a.cmd=='calibrate':
        if status()['active']:raise ValueError('End the current camera session first.')
        return dict(open_window('calibrate'),operation='calibration wizard')
    if a.cmd=='calibration':
        report=max(DIRECT.glob('Plate_*.json'),key=lambda p:p.stat().st_mtime_ns,default=None)
        return dict(profile=read_json(STATE/'plate-profile.json') or {'id':'factory'},
                    report=str(report) if report else None,latest=read_json(report) if report else None)
    if a.cmd=='snapshot':
        d=status()
        if not d['active'] or not d.get('session') or (a.session and a.session!=d['session']):
            raise ValueError('No matching session.')
        proc=subprocess.run([str(ENGINE),'snapshot',d['session'],*(['--dashboard'] if a.dashboard else [])],text=True,
                            capture_output=True,creationflags=subprocess.CREATE_NO_WINDOW)
        result=json.loads(proc.stdout)
        if not result['ok']:raise RuntimeError(result['error'])
        return result
    if a.cmd=='status':return status()
    if a.cmd in ('pause','stop','resume','record'):return command('record' if a.cmd=='resume' else a.cmd,a.session)
    if a.cmd=='list':return dict(captures=[describe(p) for p in sorted(DIRECT.glob('Laser_*.npz'),reverse=True)])
    if a.cmd=='inspect':return inspect_capture(find(a.scan))
    if a.cmd=='retrack':
        args=[str(ENGINE),'retrack',str(a.views.resolve())]
        if a.save:args.append('--save')
        if a.poses:args.append('--poses')
        r=subprocess.run(args,capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
        info=json.loads(r.stdout)
        if not info['ok']:raise RuntimeError(info['error'])
        return info
    if a.cmd=='coverage':
        p=native_source(a.scan)
        r=subprocess.run([str(ENGINE),'coverage',str(p)],capture_output=True,
                         text=True,creationflags=subprocess.CREATE_NO_WINDOW)
        info=json.loads(r.stdout)
        if not info['ok']:raise RuntimeError(info['error'])
        return dict(id=p.stem,**info)
    if a.cmd=='block':
        quality=quality_options(a)
        if a.main and (not a.reconstruct or a.method!='faces'):
            raise ValueError('Use --main with a reconstructed mesh and the native face check.')
        if not 1<=a.radius<=250:raise ValueError('Radius must be between 1 and 250 mm.')
        if a.refine_alignment and not a.add:raise ValueError('--refine-alignment needs at least one --add pass.')
        if a.add and (a.mesh or a.method=='legacy'):raise ValueError('Use --add with a face check on the scan or --reconstruct.')
        if a.legacy_6mm and (a.mesh or a.method=='legacy'):
            raise ValueError('Use --legacy-6mm with a face check on the scan or a fresh --reconstruct.')
        if a.picks and len(a.add)!=1:raise ValueError('--picks needs a single --add pass.')
        os.environ['OPENBLAS_NUM_THREADS']='1'
        p=find(a.scan)
        info=inspect_capture(p)
        if a.method=='faces':
            args=['block',p,'--nominal',*a.nominal,'--radius',a.radius,'--base',a.base,*quality]
            if a.main:args.append('--main')
            if a.reconstruct:args.extend(['--reconstruct',a.reconstruct])
            if a.mesh:args.extend(['--mesh',a.mesh.resolve(strict=True)])
            for extra in a.add:args.extend(['--add',native_source(extra)])
            if a.picks:args.extend(['--picks',*a.picks])
            if a.refine_alignment:args.append('--refine-alignment')
            if a.legacy_6mm:args.append('--legacy-6mm')
            report=offline(*args)
        else:
            from block import measure
            if a.base in ('support','underside'):raise ValueError('The legacy fit uses the marker plane.')
            model=a.mesh
            if a.reconstruct:
                from study import reconstruct
                model,metrics=reconstruct(ENGINE,p,['--object',a.reconstruct])
            report=measure(p,a.nominal,a.radius,model,method=a.method,base=a.base)
            if a.reconstruct:
                report['in_memory_mesh']=dict(preset=a.reconstruct,triangles=metrics['triangles'],
                                              spacing_mm=metrics['spacing_mm'],
                                              boundary_edges=metrics['boundary_edges'])
        if a.mesh:report['mesh']=str(a.mesh.resolve())
        if info['warning']:report['warnings'].append(info['warning'])
        return dict(id=p.stem,**report)
    if a.cmd=='accuracy':
        if not a.simulate and any(v is not None for v in (a.angle,a.frames,a.seed)):
            raise ValueError('--angle, --frames and --seed require --simulate.')
        if a.reference and not a.stereo:raise ValueError('--reference requires --stereo.')
        if a.standard and not a.reference:raise ValueError('--standard requires --stereo and --reference.')
        if a.second_reference and (not a.reference or a.standard):
            raise ValueError('--second-reference requires --stereo and --reference with metal detection.')
        files=[v.resolve(strict=True) for v in (a.journals or ([a.stereo] if a.stereo else []))]
        reference=find(a.reference) if a.reference else None
        secondary=find(a.second_reference) if a.second_reference else None
        if secondary and (secondary.resolve()==reference.resolve() or files[0].name==secondary.stem+'_stereo.bin'):
            raise ValueError('Choose two distinct scans separate from the stereo burst.')
        if reference and files[0].name==reference.stem+'_stereo.bin':
            raise ValueError('Use a separate reference recording or use --journals for withheld views.')
        result=dict(camera_started=False,synthetic={k:offline('test-'+k) for k in ('plate','targets','stripes')},
                    interpretation='Offline algorithm checks. Reference agreement cannot certify physical accuracy.')
        if a.simulate:
            result['synthetic']['turn']=offline('test-object',240 if a.frames is None else a.frames,
                0 if a.seed is None else a.seed,51 if a.angle is None else a.angle,a.simulate,'--stages')
        if a.surface_study:
            from range_checks import surface_study
            result['synthetic']['surface_fitting']=surface_study(ENGINE)
        if files:
            from compare_markers import evaluate
            result['marker_repeatability']=evaluate(ENGINE,files,False)
        if a.journals:
            from compare_views import compare_views
            result['withheld_views']=compare_views(ENGINE,files)
        if reference:
            from compare_stripes import compare
            result['laser']=compare(ENGINE,files[0],reference,not a.standard)
            result['sample_budget']=compare(ENGINE,files[0],reference,not a.standard,budget=True)
            if not a.standard:
                from compare_recovery import measure
                result['faint_recovery']=measure(ENGINE,files[0],reference,secondary)
        return result
    if a.cmd in ('check','objects','version'):
        r=subprocess.run([str(ENGINE),a.cmd],capture_output=True,
                         text=True,creationflags=subprocess.CREATE_NO_WINDOW)
        info=json.loads(r.stdout)
        if not info['ok']:raise RuntimeError(info['error'])
        return dict(**info,camera=status()) if a.cmd=='check' else info
    if a.cmd in ('scan','start'):
        if getattr(a,'measure_only',False) and a.replay_data:
            raise ValueError('Cannot save replay data with --measure-only.')
        if not 1<=a.seconds<=1800:raise ValueError('Seconds must be between 1 and 1800.')
        if not 200<=a.near<a.far<=400:raise ValueError('Invalid range. Use 200 to 400 mm.')
        if a.roi:
            x,y,u,v=a.roi
            if not (0<=x<u<=640 and 0<=y<v<=512):raise ValueError("ROI is in 640 by 512 preview coordinates.")
        if status()['active']:raise RuntimeError('Camera already in use. Check status.')
    if a.cmd=='scan':
        result=subprocess.run([str(ENGINE),'scan',*sys.argv[2:]],capture_output=True,
                              text=True,creationflags=subprocess.CREATE_NO_WINDOW)
        if not result.stdout:raise RuntimeError(result.stderr or 'Camera process stopped.')
        info=json.loads(result.stdout)
        if not info['ok']:raise RuntimeError(info['error'])
        return describe(find(info['id'])) if info.get('id') else info
    if a.cmd=='start':
        child=subprocess.Popen([str(ENGINE),'scan','--seconds',str(a.seconds),*sys.argv[2:]],
            creationflags=subprocess.CREATE_NO_WINDOW,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        for _ in range(60):
            time.sleep(.15)
            s=status()
            if s.get('pid')==child.pid and s.get('active'):return s
            if child.poll() is not None:raise RuntimeError('Capture exited during startup. Check status.')
        raise RuntimeError(f"Could not confirm startup of process {child.pid}. Check status.")
    if a.cmd=='points':
        args=['points',native_source(a.scan),'--distance',a.distance]
        if a.evidence:args.extend(['--evidence',a.evidence])
        if a.keep_plate:args.append('--keep-plate')
        if a.recorded_depth:args.append('--recorded-depth')
        if a.part:args.append('--part')
        if a.dry_run:args.append('--dry-run')
        return offline(*args)
    if a.cmd=='mesh':
        quality=quality_options(a)
        if a.feature_mm:
            if a.rays or a.evidence=='all':
                raise ValueError('A feature width requires native Fine detail and Adaptive or Blue evidence.')
            if a.pitch is not None and 2*a.pitch>a.feature_mm:
                raise ValueError('Choose a grid pitch no larger than half the feature width.')
        if a.rays and (a.estimator or a.confidence is not None or a.surfels or a.largest or a.smooth or a.detail):
            raise ValueError('Choose raw rays or a surface estimator.')
        if a.full_scene and (a.part or a.small or a.cut or a.picks):raise ValueError('Choose either full scene or a crop.')
        if (a.evidence or a.full_scene) and (a.smooth or a.largest):raise ValueError('Evidence and full scene require native meshing.')
        if a.legacy_6mm and (a.smooth or a.largest):raise ValueError('--legacy-6mm requires the native mesher.')
        if a.refine_alignment and not a.add:raise ValueError('--refine-alignment needs at least one --add pass.')
        if a.dry_run and (a.share or a.largest or a.smooth):
            raise ValueError('--dry-run is for the native mesher without --share, --largest or --smooth.')
        if a.support is not None and not .1<=a.support<=100:raise ValueError('Support must be between 0.1 and 100.')
        p=find(a.scan) if a.largest or a.smooth else native_source(a.scan)
        if not (a.largest or a.smooth):
            cmd=[str(ENGINE),'mesh',str(p),*quality]
            if a.dry_run:cmd.append('--dry-run')
            if a.object:cmd.extend(['--object',a.object])
            if a.evidence:cmd.extend(['--evidence',a.evidence])
            if a.rays:cmd.append('--rays')
            if a.full_scene:cmd.append('--full-scene')
            if a.confidence is not None:cmd.extend(['--confidence',str(a.confidence)])
            if a.estimator:cmd.extend(['--estimator',a.estimator])
            if a.pitch is not None:cmd.extend(['--pitch',str(a.pitch)])
            if a.support is not None:cmd.extend(['--support',str(a.support)])
            if a.cut:cmd.append('--cut')
            if a.repeat!='off':cmd.extend(['--repeat',a.repeat])
            if a.small:cmd.append('--small')
            if a.surfels:cmd.append('--surfels')
            if a.part:cmd.append('--part')
            if a.main:cmd.append('--main')
            if a.refine_alignment:cmd.append('--refine-alignment')
            if a.legacy_6mm:cmd.append('--legacy-6mm')
            if a.picks:
                if len(a.add)!=1:raise ValueError('--picks requires a single --add capture')
                cmd.extend(['--picks',*a.picks])
            for other in a.add:cmd.extend(['--add',str(native_source(other))])
            r=subprocess.run(cmd,text=True,capture_output=True,
                             creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
            if not r.stdout:raise RuntimeError(r.stderr or 'Mesh process stopped.')
            info=json.loads(r.stdout)
            if not info['ok']:raise RuntimeError(info['error'])
            if a.share:
                STATE.mkdir(exist_ok=True)
                tmp=STATE/f'show-{os.getpid()}.tmp'
                tmp.write_text(Path(info['mesh']).stem,encoding='ascii')
                tmp.replace(STATE/'show.txt')
                info['queued_for_viewer']=True
            return info
        if a.small or a.surfels or a.add or a.part or a.main or a.share or a.picks or a.repeat!='off':raise ValueError('These options require the native mesher. Omit --smooth and --largest.')
        from capture import build
        from fusion import priority
        priority()
        if a.object or a.confidence is not None or a.estimator:raise ValueError('Object settings, estimator and confidence require the native mesher.')
        dest,report=build(p,.2 if a.pitch is None else a.pitch,2 if a.support is None else a.support,a.largest,a.smooth,a.cut)
        return dict(mesh=str(dest),report=report)


if __name__=='__main__':
    try:
        result=main(parser().parse_args())
        print(json.dumps({'ok':True,**result}))
    except Exception as exc:
        print(json.dumps(dict(ok=False,error=str(exc))))
        sys.exit(1)
