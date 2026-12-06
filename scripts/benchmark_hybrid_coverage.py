#!/usr/bin/env python3
"""Fixed terrain matrix and ablations with common swept-footprint evaluation."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import resource
import statistics
import subprocess
import sys
from time import monotonic

from shapely.geometry import Polygon, box
from shapely.ops import unary_union
from shapely.affinity import rotate

from agri_base.path_geometry import rotation_envelope
from agri_path_planning.hybrid import optimize_hybrid, optimized_parameters, score_terms
from agri_path_planning.hybrid_geometry import (Leg, sample_actions, work_footprint, footprint_metrics,
                                              action_statistics, validate_hybrid_path)
from agri_path_planning.native_layouts import partition_cells, best_rows
from agri_path_planning.native_route import plan_native_route

BASELINES = ('fixed','longest','pca','fields2cover','enumeration','features','hybrid')
ABLATIONS = ('no_pca','no_significance','no_features','no_cache','no_rings','no_gap',
             'before_courseplay','no_even_rows','no_four_entries','no_swath_order')


def terrain():
    def field_with_holes(*holes):
        return Polygon(box(0,0,24,17).exterior, [hole.exterior for hole in holes])

    def neck(width):
        return unary_union([box(0,0,8,8),box(8,3,13,3+width),box(13,0,21,8)])

    noisy = [(i,-.024*math.sin(i*1.3)) for i in range(23)] + [(22,13),(0,13)]
    density = [(i*.001,0) for i in range(91)] + [(22,0),(22,13),(0,13)]
    return {
        'rectangle': rotate(box(0,0,22,12),17),
        'elongated': rotate(box(0,0,30,5),32),
        'near_square': rotate(box(0,0,16,15.8),23),
        'convex': Polygon([(0,0),(22,1),(28,7),(17,15),(3,16),(-3,6)]),
        'concave': Polygon([(0,0),(24,0),(24,8),(9,8),(9,16),(0,16)]),
        'single_hole': field_with_holes(box(9,5,14,10)),
        'multiple_holes': field_with_holes(box(4,5,8,11), box(14,4,20,8)),
        'near_boundary': field_with_holes(box(.2,3,5,11)),
        'narrow_usable': neck(.75),
        'disconnected': neck(.14),
        'noisy_border': Polygon(noisy),
        'uneven_vertices': Polygon(density),
    }


def native_reference(field, parameters):
    start = monotonic()
    env = rotation_envelope(parameters['robot_length'], parameters['robot_width'], parameters['rotation_safety_margin'])
    safe = field.buffer(-env['headland_width_m'], join_style=2)
    budget = parameters['hybrid_search']['search_time_s']
    def check():
        if monotonic()-start >= budget:
            raise TimeoutError('对照算法达到规划时间预算')
    tool, speeds = optimized_parameters(parameters)
    try:
        prepared = partition_cells(safe, 'NONE', None, check)
        generated = best_rows(prepared, tool['width_m'], 'NSwath', check)
        _, details = plan_native_route(generated, check)
        legs = []
        for visit, connection in zip(details['swath_visits'],details['native_route_connections']):
            legs.extend(Leg(a,b,'TRANSIT') for a,b in zip(connection,connection[1:]))
            row = generated['expected'][visit['swath_id']]
            a,b = row['start'],row['end']
            if visit['row_orientation'] == 'REVERSED':
                a,b = b,a
            legs.append(Leg(a,b,'BODY',visit['cell_id']))
        poses, actions = sample_actions(legs, parameters['sampling_distance'], *speeds, check)
        validate_hybrid_path(poses,field,env,actions)
        stats = action_statistics(actions)
        c,r,_ = footprint_metrics(field,[work_footprint(leg,tool) for leg in legs if leg.kind=='BODY'],check)
        cp,rp = (100*p.area/field.area for p in (c,r))
        _, cost = score_terms(field, tool['width_m'], cp,rp,stats['length_m'],stats['point_turn_count'])
        return {'state':'SUCCEEDED','selected':dict(**stats,coverage_percent=cp,overlap_percent=rp,score=cost),
                'elapsed_seconds':monotonic()-start,'full_evaluations':1,'ortools_calls':1}
    except (ValueError, TimeoutError) as exc:
        return {'state':'FAILED','reason':str(exc),'elapsed_seconds':monotonic()-start,'selected':None}


def worker(name, variant, seconds, candidate_budget):
    field = terrain()[name]
    p = dict(robot_length=.45, robot_width=.2, rotation_safety_margin=.05, operation_width=1.,
             sampling_distance=.12, quality_resolution=.08, hybrid_search={'search_time_s':seconds,'candidate_budget':candidate_budget})
    if variant=='fields2cover':
        report = native_reference(field,p)
    else:
        report = optimize_hybrid(field.wkb,p,variant=variant)['optimization']
    report['peak_rss_mb'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('.diagnostics/hybrid_coverage'))
    parser.add_argument('--seconds', type=float, default=20.)
    parser.add_argument('--candidate-budget', type=int, default=600)
    parser.add_argument('--variants', nargs='+', choices=BASELINES+ABLATIONS, default=BASELINES+ABLATIONS)
    parser.add_argument('--fields', nargs='+', choices=tuple(terrain()), default=tuple(terrain()))
    parser.add_argument('--worker', nargs=2, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        print(json.dumps(worker(*args.worker,args.seconds,args.candidate_budget),allow_nan=False))
        return
    args.output.mkdir(parents=True,exist_ok=True)
    details = args.output/'cases'
    details.mkdir(exist_ok=True)
    inputs = {name: field.wkt for name,field in terrain().items() if name in args.fields}
    (args.output/'inputs.json').write_text(json.dumps(inputs,indent=2))
    root = Path(__file__).resolve().parents[1]
    package = root/'agri_robot_ws/src/agri_path_planning/agri_path_planning'
    sources = sorted((*package.glob('*.py'), Path(__file__)))
    manifest = {'variants':args.variants,'fields':args.fields,'search_time_s':args.seconds,'candidate_budget':args.candidate_budget,
                'body_length_m':.45,'body_width_m':.2,'margin_m':.05,'work_width_m':1.,
                'input_sha256':{key:hashlib.sha256(text.encode()).hexdigest() for key,text in inputs.items()},
                'source_sha256':{str(path.resolve().relative_to(root)):hashlib.sha256(path.read_bytes()).hexdigest()
                                 for path in sources},
                'git_head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()}
    (args.output/'manifest.json').write_text(json.dumps(manifest,indent=2))
    results = []
    metrics = ('coverage_percent','overlap_percent','length_m','point_turn_count',
               'work_length_m','transit_length_m','score')
    for variant in args.variants:
        for field in args.fields:
            try:
                proc = subprocess.run([sys.executable,'-B',__file__,'--worker',field,variant,
                                       '--seconds',str(args.seconds),'--candidate-budget',str(args.candidate_budget)], text=True,capture_output=True,timeout=args.seconds+30)
            except subprocess.TimeoutExpired:
                proc = None
            if proc is None:
                report = {'state':'ERROR','reason':'外部实验进程超时'}
            elif proc.returncode:
                report = {'state':'ERROR','reason':proc.stderr[-2500:]}
            else:
                report = json.loads(proc.stdout)
            (details/f'{variant}_{field}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            selected = report.get('selected') or {}
            row = dict(variant=variant,field=field,state=report['state'],
                **{k:selected.get(k) for k in metrics},
                **{k:report.get(k) for k in ('reason','elapsed_seconds','peak_rss_mb','evaluated_count',
                                             'full_evaluations','ortools_calls','stop_reason')})
            results.append(row)
            print(variant,field,row['state'],row['score'],flush=True)
    with (args.output/'results.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    summary = {}
    for variant in args.variants:
        rows = [r for r in results if r['variant']==variant and r['state']=='SUCCEEDED']
        summary[variant] = {'success':len(rows)}
        for key in (*metrics,'elapsed_seconds','peak_rss_mb','full_evaluations','ortools_calls'):
            values=[r[key] for r in rows if r[key] is not None]
            summary[variant][key] = statistics.mean(values) if values else None
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    by_field = {(r['field'],r['variant']):r for r in results if r['state']=='SUCCEEDED'}
    comparable = []
    for field in args.fields:
        a,b = (by_field.get((field, variant)) for variant in ('hybrid','enumeration'))
        if a and b:
            comparable.append({'field':field,'score_delta':a['score']-b['score'],
                               'quality_within_0_01':abs(a['score']-b['score'])<=.01,
                               'hybrid_s':a['elapsed_seconds'],'enumeration_s':b['elapsed_seconds']})
    (args.output/'paired_enumeration.json').write_text(json.dumps(comparable,indent=2))


if __name__ == '__main__':
    main()
