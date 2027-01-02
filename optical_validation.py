# SPDX-License-Identifier: AGPL-3.0-or-later
"""Run complete synthetic turns through the offline C++ camera model and pipeline."""
import argparse
import json
import os
from pathlib import Path
import subprocess
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from native_engine import ENGINE


def measure(engine,seed,angle,material,frames=240):
    r=subprocess.run([engine,'test-object',str(frames),str(seed),str(angle),material,'--stages'],
        capture_output=True,timeout=360,creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS|subprocess.CREATE_NO_WINDOW)
    if not r.stdout:raise RuntimeError('No result from synthetic turn.')
    data=json.loads(r.stdout)
    if r.returncode or not data.get('ok'):raise ValueError(data)
    truth=data['true_mm']
    record=dict(seed=seed,angle_deg=angle,material=material,frames=frames,truth_mm=truth,
                plate_center_depth_mm=data['plate_center_depth_mm'],support_height_mm=data['support_height_mm'],
                laser=data['laser'],detected=data['visible_markers'],corrected=data['corrected_markers'],
                extra_before_sampling=data['extra_before_sampling'])
    for method in ('ideal','true_poses','ellipse_centres','original','strong_only','metal_detector','refined'):
        if method=='strong_only' and material!='metal':continue
        if method=='metal_detector' and material!='mixed':continue
        item=data.get(method,{})
        result={k:item[k] for k in ['views','retained','markers','max_gap_deg','triangles','largest_percent',
                                    'boundary_edges','nonmanifold_edges','surface','error','mesh_error'] if k in item}
        for stage in ['points','mesh']:
            fit=item.get(stage,{})
            sizes=[d['mm'] for d in fit.get('dimensions',[])]
            result[stage+'_mm']=sizes
            result[stage+'_grid_range_mm']=[d['grid_range_mm'] for d in fit.get('dimensions',[])]
            result[stage+'_min_face_pct']=[min(d['observed_grid_pct']) for d in fit.get('dimensions',[])]
            if len(sizes)==3:result[stage+'_error_mm']=np.subtract(sizes,truth).round(6).tolist()
            elif fit:result[stage+'_warnings']=fit.get('warnings',[])
        record[method]=result
    return record


def summary(rows):
    report={'turns':len(rows),'angles_deg':sorted(set(r['angle_deg'] for r in rows))}
    methods=['ideal','true_poses','ellipse_centres','original','refined']
    if rows and all('strong_only' in r for r in rows):methods.insert(-1,'strong_only')
    if rows and all('metal_detector' in r for r in rows):methods.insert(-1,'metal_detector')
    # Assess all reconstructed meshes, even if a face could not be measured.
    # A marker-only transform places the part on the independent reference.
    report['surface']={}
    for method in methods:
        items=[r[method]['surface'] for r in rows if 'all' in r[method].get('surface',{})]
        if not items:continue
        score=dict(turns=len(items),bore_sites=sum(a['bore_sites'] for a in items),
                   obstructed_bore_sites=sum(a['obstructed_bore_sites'] for a in items))
        for name in ['coverage_pct','within_015_pct','median_mm','p95_mm']:
            values=[a['all'][name] for a in items if name in a['all']]
            if values:score['mean_of_turn_'+name]=round(float(np.mean(values)),6)
        report['surface'][method]=score
    for stage in ('points','mesh'):
        name=stage+'_error_mm'
        common=[r for r in rows if all(name in r[k] for k in methods)]
        data={k:sum(name in r[k] for r in rows) for k in methods}
        out=dict(complete_by_stage=data,fully_paired_turns=len(common))
        for method in methods:
            diff=np.array([r[method][name] for r in common])
            if not len(diff):continue
            out[method]=dict(count=diff.size,mae_mm=round(float(abs(diff).mean()),6),
                    median_absolute_mm=round(float(np.median(abs(diff))),6),
                    p95_absolute_mm=round(float(np.percentile(abs(diff),95)),6),
                    max_absolute_mm=round(float(abs(diff).max()),6),signed_mean_by_axis_mm=diff.mean(0).round(6).tolist())
        if common:
            for other in ['original','ellipse_centres']+[k for k in ('strong_only','metal_detector') if k in methods]:
                count=sum(float(np.mean(np.abs(r['refined'][name])))<float(np.mean(np.abs(r[other][name]))) for r in common)
                out['turns_lower_error_vs_'+other]=count
        report[stage]=out
    return report


def cases():
    for j,tilt in enumerate([30,38,46,54,60,64]):
        for seed in (201+j,211+j):
            for material in ('metal','matte','solid'):
                yield seed,tilt,material


def benchmark(engine):
    rows=[measure(engine,*case) for case in cases()]
    return dict(synthetic=True,description='Rectified images and simulated reflectance. Fixed 0.20 mm balanced mesh for every stage.',
                summary=summary(rows),by_material={m:summary([r for r in rows if r['material']==m]) for m in ('metal','matte','solid')},
                runs=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine',type=Path,default=ENGINE)
    args=parser.parse_args()
    print(json.dumps(benchmark(args.engine),indent=2))
