#!/usr/bin/env python3
"""Compare the current smart planner with a bounded native Fields2Cover portfolio."""

import argparse
from collections import Counter
import csv
from datetime import datetime
import hashlib
import json
from itertools import product
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
from time import monotonic, sleep


ROOT = Path(__file__).resolve().parents[1]
DATASET = ROOT / 'open_navigation_ws/src/fields2Benchmark_Dataset'
METHODS = ('current', 'fields2cover')
METRICS = ('coverage_percent', 'overlap_percent', 'length_m', 'transit_length_m', 'point_turn_count', 'score')


class TimeBudgetExceeded(Exception):
    pass


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def project(path):
    from pyproj import CRS, Transformer
    from shapely import wkt
    from shapely.affinity import translate
    from shapely.errors import ShapelyError
    from shapely.ops import transform

    try:
        raw = wkt.loads(path.read_text())
    except ShapelyError as exc:
        raise ValueError(f'无法解析地块 WKT：{exc}') from exc
    if raw.geom_type != 'Polygon' or not raw.is_valid or raw.is_empty:
        raise ValueError('输入必须为有效单地块 WKT Polygon，孔洞可保留')
    lon, lat = raw.centroid.x, raw.centroid.y
    if not (-180 <= lon <= 180 and -80 <= lat <= 84):
        raise ValueError('输入 WKT 应使用 WGS84 经纬度')
    epsg = (32600 if lat >= 0 else 32700) + min(60, int((lon + 180) // 6) + 1)
    projected = transform(Transformer.from_crs(4326, CRS.from_epsg(epsg), always_xy=True).transform, raw)
    center = projected.centroid
    field = translate(projected, -center.x, -center.y)
    if not field.is_valid or field.area < .1:
        raise ValueError('投影后地块无效或面积太小')
    return field, {'epsg': epsg, 'utm_origin': [center.x, center.y], 'area_m2': field.area,
                   'holes': len(field.interiors), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def evaluate(field, points, actions, envelope, tool, check, *, boundary_approach=None):
    from agri_path_planning.hybrid import score_terms
    from agri_path_planning.hybrid_geometry import (action_statistics, footprint_metrics,
                                                  planned_footprints, validate_hybrid_path)

    validate_hybrid_path(points, field, envelope, actions, boundary_approach=boundary_approach)
    stats = action_statistics(actions)
    covered, overlap, _ = footprint_metrics(field, planned_footprints({'actions': actions, 'tool_footprint': tool}), check)
    coverage, repeat = (100 * area / field.area for area in (covered.area, overlap.area))
    _, score = score_terms(field, tool['width_m'], coverage, repeat, stats['length_m'], stats['point_turn_count'])
    return dict(**stats, coverage_percent=coverage, overlap_percent=repeat, score=score)


def comparison_region(field, parameters):
    from agri_base.path_geometry import rotation_envelope
    from agri_path_planning.contour import pieces

    envelope = rotation_envelope(parameters['robot_length'], parameters['robot_width'],
                                 parameters['rotation_safety_margin'], parameters.get('rotation_center_x', 0.),
                                 parameters.get('rotation_center_y', 0.))
    components = pieces(field.buffer(-envelope['headland_width_m'], join_style=2))
    safe = min(components, key=lambda part: (-part.area, part.bounds), default=None)
    return envelope, safe


def comparison_approach(field, parameters):
    from shapely.geometry import Point
    from shapely.ops import nearest_points
    from agri_path_planning.hybrid_geometry import validate_boundary_approach

    envelope, safe = comparison_region(field, parameters)
    if safe is None:
        return None
    # Keep a small additional margin so reloading the geometry preserves the inside endpoint.
    inner = safe.buffer(-1e-5, join_style=2)
    if inner.is_empty:
        inner = safe
    coords = list(field.exterior.coords)
    edges = sorted((tuple(sorted((a, b))) for a, b in zip(coords, coords[1:]) if a != b),
                   key=lambda edge: (-math.dist(*edge), edge))
    starts = [Point((a[0]+b[0])/2, (a[1]+b[1])/2) for a, b in edges]
    starts.append(nearest_points(field.exterior, inner)[0])
    for point in starts:
        start, anchor = point.coords[0], nearest_points(inner, point)[0].coords[0]
        try:
            validate_boundary_approach(field, envelope, start, anchor)
        except ValueError:
            continue
        return start, anchor
    raise ValueError('外边界找不到可避开禁入区的直线接入段')


def native_regions(field, safe, envelope, width, max_rings):
    import fields2cover as f
    from shapely import wkt
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from agri_path_planning.hybrid_layout import contour_blocks
    from agri_path_planning.point_turn_planner import field_cell

    yield 0, safe, ()
    exterior = f.Cells(field_cell(Polygon(field.exterior), f))
    generator = f.HG_Const_gen()
    offset = max(0., envelope['headland_width_m'] - width / 2)
    if offset:
        exterior = generator.generateHeadlands(exterior, offset)
    layers = generator.generateHeadlandSwaths(exterior, width, max_rings, True)
    perimeter = ()
    for count, layer in enumerate(layers, 1):
        geometry = unary_union([wkt.loads(layer.getGeometry(i).exportToWkt()) for i in range(layer.size())])
        ring = contour_blocks(geometry, safe, 'PERIMETER')
        if not ring:
            break
        perimeter = (*ring, *perimeter)
        body = generator.generateHeadlandArea(exterior, width, count)
        core = unary_union([wkt.loads(body.getGeometry(i).exportToWkt()) for i in range(body.size())]).intersection(safe)
        if core.is_empty:
            break
        yield count, core, perimeter


def route_legs(prepared, details, perimeter, router, boundary_approach):
    from agri_path_planning.hybrid_geometry import Leg
    from agri_path_planning.hybrid_route import link
    from agri_path_planning.native_route import native_legs

    legs = native_legs(prepared, details)
    for block in perimeter:
        for leg in block.legs:
            legs.extend(link(router, legs[-1].end, leg.start))
            legs.append(leg)
    if boundary_approach is not None and legs:
        start, anchor = boundary_approach
        legs[:0] = [Leg(start, anchor, 'TRANSIT'), *link(router, anchor, legs[0].start)]
    return legs


def native_best(field, parameters, seconds, candidate_limit, max_rings, route_seconds, *, boundary_approach=None):
    from shapely.geometry import Point
    from agri_path_planning.hybrid import optimized_parameters
    from agri_path_planning.hybrid_geometry import sample_actions
    from agri_path_planning.native_layouts import OBJECTIVES, PARTITIONS, best_rows, partition_cells
    from agri_path_planning.native_route import plan_native_route, reversed_route
    from agri_path_planning.point_turn_planner import StraightRouter

    started = monotonic()

    def check():
        if monotonic() - started >= seconds:
            raise TimeBudgetExceeded()

    envelope, safe = comparison_region(field, parameters)
    anchor = boundary_approach[1] if boundary_approach is not None else None
    if safe is None or (anchor is not None and not safe.covers(Point(anchor))):
        reason = '固定安全偏移后没有可通行区域' if safe is None else '共同接入终点不在车辆安全区域内'
        return dict(state='FAILED', reason=reason, elapsed_seconds=monotonic()-started,
                    selected=None, candidates=[], actions=[], coverage_constraint_enabled=False)
    router = StraightRouter(safe, check)
    tool, speeds = optimized_parameters(parameters)
    candidates, best, actions, stop_reason = [], None, [], None
    verified_max = None
    route_calls = 0
    try:
        regions = list(native_regions(field, safe, envelope, tool['width_m'], max_rings))
        # Try every ring count early, then proceed to alternative decompositions.
        for kind, angle in PARTITIONS:
            for count, core, perimeter in regions:
                check()
                label = {'ring_count': count, 'decomposition': kind, 'split_angle_rad': angle}
                try:
                    partition = partition_cells(core, kind, angle, check)
                except (ValueError, RuntimeError) as exc:
                    candidates.append(dict(**label, state='REJECTED', reason=str(exc)))
                    continue
                for objective in OBJECTIVES:
                    try:
                        prepared = best_rows(partition, tool['width_m'], objective, check)
                    except (ValueError, RuntimeError, IndexError) as exc:
                        candidates.append(dict(**label, swath_objective=objective, state='REJECTED', reason=str(exc)))
                        continue
                    depot_options = (None, anchor) if anchor is not None else (None,)
                    for depot, guided in product(depot_options, (False, True)):
                        if route_calls >= candidate_limit:
                            stop_reason = 'CANDIDATES'
                            break
                        candidate = dict(**label, swath_objective=objective,
                                         route_search='GUIDED_LOCAL_SEARCH' if guided else 'AUTOMATIC',
                                         route_seed='DEPOT_GUIDED' if depot is not None else 'FREE_OPEN_ROUTE')
                        try:
                            route_calls += 1
                            vertices, details = plan_native_route(prepared, check, entry_anchor=depot,
                                                                 guided_local_search=guided, time_limit_seconds=route_seconds)
                        except (ValueError, RuntimeError, IndexError) as exc:
                            candidates.append(dict(**candidate, state='REJECTED', reason=str(exc)))
                            continue
                        for reverse in ((False, True) if anchor is not None else (False,)):
                            option = dict(**candidate, reversed_visit_order=reverse)
                            try:
                                route = reversed_route(vertices, details)[1] if reverse else details
                                legs = route_legs(prepared, route, perimeter, router, boundary_approach)
                                points, route_actions = sample_actions(legs, parameters['sampling_distance'], *speeds, check)
                                score = evaluate(field, points, route_actions, envelope, tool, check,
                                                 boundary_approach=boundary_approach)
                            except (ValueError, RuntimeError, IndexError) as exc:
                                candidates.append(dict(**option, state='REJECTED', reason=str(exc)))
                                continue
                            coverage = score['coverage_percent']
                            verified_max = coverage if verified_max is None else max(coverage, verified_max)
                            option.update(score)
                            option['state'] = 'EVALUATED'
                            if best is None or candidate_key(option) < candidate_key(best):
                                best, actions = option, route_actions
                            candidates.append(option)
                    if stop_reason:
                        break
                if stop_reason:
                    break
            if stop_reason:
                break
    except TimeBudgetExceeded:
        stop_reason = 'TIME'
    reason = ('已从完成验证的原生候选中择优' if best else
              '没有组合通过完整路线验证，请查看候选拒绝原因')
    return dict(state='SUCCEEDED' if best else 'FAILED', reason=reason, stop_reason=stop_reason,
                elapsed_seconds=monotonic()-started, selected=best, highest_verified_coverage_percent=verified_max,
                candidates=candidates, ortools_calls=route_calls, actions=actions, coverage_constraint_enabled=False)


def candidate_key(candidate):
    return candidate['score'], -candidate['coverage_percent'], candidate['length_m']


def current_plan(field, parameters, *, boundary_approach=None):
    from agri_path_planning.hybrid import optimize_hybrid

    started = monotonic()
    plan = optimize_hybrid(field.wkb, parameters, boundary_approach=boundary_approach)
    elapsed = monotonic() - started
    report = plan['optimization']
    metadata = plan['metadata']
    actions = metadata.get('actions', [])
    if plan['points']:
        common = evaluate(field, plan['points'], actions, metadata['rotation_envelope'], metadata['tool_footprint'],
                          lambda: None, boundary_approach=boundary_approach)
        for metric in METRICS:
            if not math.isclose(common[metric], report['selected'][metric], abs_tol=1e-8):
                raise ValueError(f'当前规划归档与统一评价不一致：{metric}')
    return {**report, 'elapsed_seconds': elapsed, 'actions': actions}


def worker(job_path, method):
    from shapely import wkt

    job = json.loads(job_path.read_text())
    field = wkt.loads(job_path.with_name('field.wkt').read_text())
    if hasattr(os, 'sched_getaffinity'):
        cpus = sorted(os.sched_getaffinity(0))
        os.sched_setaffinity(0, cpus[:2])
    settings = job['parameters']
    start, anchor = job.get('common_start_xy'), job.get('common_safe_entry_xy')
    approach = (tuple(start), tuple(anchor)) if start is not None and anchor is not None else None
    report = (current_plan(field, settings, boundary_approach=approach) if method == 'current' else
              native_best(field, settings, job['seconds'], job['candidate_limit'], job['native_max_rings'], job['tsp_time'],
                          boundary_approach=approach))
    actions = report['actions']
    actual_start = actions[0]['start'][:2] if actions else None
    if report['state'] == 'SUCCEEDED' and approach is not None:
        if actual_start is None or math.dist(actual_start, start) > 1e-7:
            raise ValueError('规划结果与对照共同起点不一致')
    report.update(common_start_xy=start if approach else None, common_safe_entry_xy=anchor,
                  boundary_approach_length_m=math.dist(*approach) if approach else None, path_start_xy=actual_start)
    write_json(job_path.with_name(f'{method}.json'), report)


def run_worker(job_path, method, seconds, rss_limit):
    target = job_path.with_name(f'{method}.json')
    started = monotonic()
    peak, stop = 0., None
    with job_path.with_name(f'{method}.log').open('w') as log:
        proc = subprocess.Popen([sys.executable, '-B', __file__, '--worker', str(job_path), method],
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            while proc.poll() is None:
                status = Path(f'/proc/{proc.pid}/status')
                try:
                    rss = next(float(line.split()[1])/1024 for line in status.read_text().splitlines()
                               if line.startswith('VmRSS:'))
                    peak = max(peak, rss)
                except (OSError, StopIteration):
                    pass
                if peak > rss_limit:
                    stop = 'MEMORY_LIMIT'
                elif monotonic() - started > seconds + 10.:
                    stop = 'WORKER_TIMEOUT'
                if stop:
                    break
                sleep(.10)
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()
    if proc.returncode == 0 and target.is_file():
        result = json.loads(target.read_text())
    else:
        result = dict(state=stop or 'ERROR', reason=f'工作进程退出码 {proc.returncode}，请查看 {method}.log',
                      elapsed_seconds=monotonic()-started, selected=None)
        write_json(target, result)
    result['peak_rss_mb'] = peak
    return result


def plot_comparison(path, field, work_width, results):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.collections import LineCollection
    from matplotlib.figure import Figure
    from matplotlib.lines import Line2D

    styles = {
        'BODY': ('Main work', '#2276a3', 1.2, 'solid'),
        'PERIMETER': ('Outer work', '#188254', 1.4, 'solid'),
        'OBSTACLE': ('Obstacle work', '#ad690f', 1.3, 'solid'),
        'TRANSIT': ('Transit', '#747d8c', .8, 'dashed'),
    }
    captions = {'current': 'Current smart planner', 'fields2cover': 'Fields2Cover'}
    start_color, finish_color = '#136b41', '#ba4740'

    figure = Figure(figsize=(11.8, 6.6))
    FigureCanvasAgg(figure)
    panels = figure.subplots(1, 2, sharex=True, sharey=True)
    figure.suptitle(f'{path.stem}  |  {work_width:g} m work width', fontsize=16, fontweight='bold')
    for ax, method in zip(panels, METHODS):
        result = results[method]
        for ring in (field.exterior, *field.interiors):
            ax.plot(*ring.xy, color='#223246', linewidth=1., zorder=4)
        ax.set_aspect('equal')
        ax.set_xlabel('Easting (m)')
        ax.grid(alpha=.18)
        seconds = result.get('elapsed_seconds')
        timing = f'Planning time: {seconds:.2f} s' if seconds is not None else 'Planning time: unavailable'
        common_start = result.get('common_start_xy')
        if common_start is not None:
            ax.scatter(*common_start, c=start_color, s=24, zorder=5)

        selected = result.get('selected')
        if not selected:
            best_coverage = result.get('highest_verified_coverage_percent')
            status = result['state']
            if best_coverage is not None:
                status += f'\nBest validated coverage {best_coverage:.2f}%'
            ax.set_title(f'{captions[method]}\n{status}\n{timing}', fontsize=10)
            continue

        actions = result['actions']
        segments = {kind: [] for kind in styles}
        for action in actions:
            kind = action['type']
            if kind in segments:
                segments[kind].append((action['start'][:2], action['end'][:2]))
        for kind, (_, color, line_width, line_style) in styles.items():
            ax.add_collection(LineCollection(segments[kind], colors=color, linewidths=line_width,
                                             linestyles=line_style), autolim=False)
        start, finish = actions[0]['start'], actions[-1]['end']
        if common_start is None:
            ax.scatter(*start[:2], c=start_color, s=24, zorder=5)
        ax.scatter(*finish[:2], c=finish_color, s=24, marker='s', zorder=5)
        ax.set_title(f'{captions[method]}\n'
                     f'Coverage {selected["coverage_percent"]:.2f}%  |  Repeat {selected["overlap_percent"]:.2f}%\n'
                     f'Length {selected["length_m"]:.1f} m  |  Point turns {selected["point_turn_count"]}  |  J {selected["score"]:.5f}\n'
                     f'{timing}',
                     fontsize=10)

    panels[0].set_ylabel('Northing (m)')
    figure.subplots_adjust(bottom=.16, top=.77, left=.09, right=.97, wspace=.13)
    legend = [Line2D([], [], color=color, linewidth=width, linestyle=style, label=label)
              for label, color, width, style in styles.values()]
    legend.extend([Line2D([], [], color=start_color, marker='o', linestyle='none', label='Common start'),
                   Line2D([], [], color=finish_color, marker='s', linestyle='none', label='Finish')])
    figure.legend(handles=legend, loc='lower center', ncol=6, frameon=False)
    figure.savefig(path, dpi=150)


def write_results(destination, rows):
    with (destination/'per_field.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    successes = {method: {r['field']: r for r in rows if r['method'] == method and r['state'] == 'SUCCEEDED'}
                 for method in METHODS}
    names = sorted(successes['current'].keys() & successes['fields2cover'].keys())
    means = {method: {metric: statistics.mean(samples[name][metric] for name in names) if names else None
                      for metric in (*METRICS, 'elapsed_seconds')} for method, samples in successes.items()}
    winners = Counter()
    for name in names:
        a, b = (successes[method][name]['score'] for method in METHODS)
        winners['tie' if abs(a-b)<1e-8 else 'current' if a < b else 'fields2cover'] += 1
    win = {method: winners[method] for method in (*METHODS, 'tie')}
    states = {method: dict(Counter(row['state'] for row in rows if row['method'] == method)) for method in METHODS}
    write_json(destination/'summary.json', dict(status=states, paired_fields=names, paired_means=means, paired_wins=win))
    md = ['# Fields2Cover 与当前一键优化离线对照', '',
          '两套路线共用起点、幅宽、净空校验和四目标代价。覆盖率用于评分。',
          '覆盖只计机具开启路段。原生候选采用有限组合与计算预算，结果只代表本轮候选。', '',
          '| 方法 | 规划成功 | 配对胜出 | 覆盖 % | 重复 % | 长度 m | 非作业 m | 点转 | 综合代价 | 规划 s |',
          '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for method in METHODS:
        vals = [f'{value:.4f}' if value is not None else '—' for value in means[method].values()]
        md.append(f'| {method} | {len(successes[method])}/{sum(states[method].values())} | {win[method]} | ' + ' | '.join(vals) + ' |')
    md.extend(['', f'双方均规划成功的配对地块 {len(names)} 个，平局 {win["tie"]} 个。均值仅在这些地块上计算。',
               '', '详见 `per_field.csv`、`manifest.json` 及 `cases/` 的原始候选和路径动作。'])
    if (destination/'plots').is_dir():
        md.extend(['', '按地块生成的路径对比图见 [plots/](plots/)。'])
    (destination/'report.md').write_text('\n'.join(md)+'\n', encoding='utf-8')


def main(sample_fields):
    from agri_path_planning.planning_options import HYBRID_DEFAULTS, WEIGHTS
    import fields2cover as f

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=DATASET)
    parser.add_argument('--fields', help='逗号分隔的地块文件名，不带 .wkt')
    parser.add_argument('--limit', type=int, default=0, help='地块数量上限，0 表示全部')
    parser.add_argument('--sample-per-country', type=int, default=0, help='每个国家按面积分层选 N 块')
    parser.add_argument('--min-holes-per-country', type=int, default=3, help='分层抽样时每国带孔地块保底数')
    parser.add_argument('--width', type=float, default=6., help='两套规划共用的机具有效幅宽，默认 6 m')
    parser.add_argument('--robot-width', type=float, default=.2)
    parser.add_argument('--robot-length', type=float, default=.45)
    parser.add_argument('--safety-margin', type=float, default=.05)
    parser.add_argument('--sampling-distance', type=float, default=.1)
    parser.add_argument('--generate-decomp', action='store_true',
                        help='当前项目算法启用 0° BCD 分区；默认关闭，与 Web 一键优化一致')
    parser.add_argument('--timeout', type=float, default=HYBRID_DEFAULTS['search_time_s'],
                        help='两套规划各自每块地的搜索预算，单位秒（默认 %(default)g）')
    parser.add_argument('--candidate-budget', type=int, default=600)
    parser.add_argument('--tsp-time-limit', type=int, default=1, help='原生 OR-Tools 单次搜索秒数')
    parser.add_argument('--native-max-rings', type=int, default=4, help='Fields2Cover 外围收边候选的最大圈数')
    parser.add_argument('--memory-limit-mib', type=int, default=1200, help='单个子进程内存上限')
    parser.add_argument('--no-plots', action='store_true', help='跳过每块地的路径对比 PNG')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if (not .1 <= args.width <= 20 or not .02 <= args.sampling_distance <= 1 or
            not .05 <= args.robot_width <= 20 or not .05 <= args.robot_length <= 20 or not 0 <= args.safety_margin <= 5 or
            not .05 <= args.timeout <= 1800 or not 1 <= args.candidate_budget <= 4000 or
            not 1 <= args.tsp_time_limit <= 60 or not 0 <= args.native_max_rings <= 4 or args.memory_limit_mib < 128 or
            min(args.limit, args.sample_per_country, args.min_holes_per_country) < 0):
        parser.error('幅宽、车辆参数、搜索预算或抽样参数超出范围')
    available = {p.stem: p for p in sorted(args.dataset.glob('*.wkt'))}
    if args.fields:
        requested = list(dict.fromkeys(name.strip() for name in args.fields.split(',') if name.strip()))
        if not requested or any(name not in available for name in requested):
            parser.error(f'找不到地块：{", ".join(name for name in requested if name not in available)}')
        paths = [available[name] for name in requested]
    elif args.sample_per_country:
        paths, _, _ = sample_fields(list(available.values()), args.sample_per_country,
                                     min_holes_per_country=min(args.min_holes_per_country, args.sample_per_country))
        paths = list(map(Path, paths))
    else:
        paths = list(available.values())
    paths = paths[:args.limit] if args.limit else paths
    if not paths:
        parser.error('未找到任何地块')

    destination = (args.output or ROOT/'.diagnostics'/f'coverage_planners_{datetime.now():%Y%m%d_%H%M%S}').resolve()
    destination.mkdir(parents=True, exist_ok=False)
    plot_dir = destination/'plots'
    if not args.no_plots:
        plot_dir.mkdir()
    params = dict(operation_width=args.width, robot_width=args.robot_width, robot_length=args.robot_length,
                  rotation_safety_margin=args.safety_margin, sampling_distance=args.sampling_distance, quality_resolution=.05,
                  generate_decomp=args.generate_decomp,
                  hybrid_search=dict(search_time_s=args.timeout, candidate_budget=args.candidate_budget))
    job = dict(parameters=params, seconds=args.timeout, candidate_limit=args.candidate_budget,
               native_max_rings=args.native_max_rings, tsp_time=args.tsp_time_limit)
    sources = Path(ROOT/'agri_robot_ws/src/agri_path_planning/agri_path_planning')
    binding = Path(f.__file__)
    native_install = ROOT/'open_navigation_ws/install/fields2cover/lib'
    source_files = [Path(__file__), *sources.glob('hybrid*.py'), *[sources/f'{name}.py' for name in
                    ('planning_options', 'optimizer', 'native_layouts', 'native_route', 'swath_planner', 'edge_gaps')], binding,
                    *binding.parent.glob('_fields2cover*.so'), native_install/'libFields2Cover.so']
    cache = ROOT/'open_navigation_ws/build/fields2cover/CMakeCache.txt'
    version = next((line.partition('=')[2] for line in cache.read_text().splitlines()
                    if line.startswith('CMAKE_PROJECT_VERSION:')), None) if cache.is_file() else None
    write_json(destination/'manifest.json', dict(**job, memory_limit_mib=args.memory_limit_mib,
        common_start_policy='OUTER_FIELD_BOUNDARY_WITH_STRAIGHT_ENTRY',
        plots=not args.no_plots, weights=WEIGHTS,
        coverage_constraint_enabled=False, fields=[str(path.resolve()) for path in paths],
        fields2cover_binding=f.__file__, fields2cover_build_version=version,
        source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                                                       for p in source_files if p.is_file()}))
    rows = []
    for path in paths:
        directory = destination/'cases'/path.stem
        directory.mkdir(parents=True)
        common_start = None
        try:
            field, info = project(path)
            approach = comparison_approach(field, params)
            common_start, anchor = approach if approach is not None else (None, None)
            (directory/'field.wkt').write_text(field.wkt+'\n')
            write_json(directory/'job.json', {**job, **info, 'common_start_xy': common_start,
                                              'common_safe_entry_xy': anchor})
            inputs_error = None
        except (ValueError, OSError) as exc:
            inputs_error = str(exc)
            info = {}
        results = {}
        for method in METHODS:
            result = (dict(state='INVALID_INPUT', reason=inputs_error) if inputs_error else
                      run_worker(directory/'job.json', method, args.timeout, args.memory_limit_mib))
            result.setdefault('common_start_xy', common_start)
            results[method] = result
            chosen = result.get('selected') or {}
            row = dict(field=path.stem, method=method, width_m=args.width, area_m2=info.get('area_m2'), holes=info.get('holes'),
                       start_x_m=common_start[0] if common_start is not None else None,
                       start_y_m=common_start[1] if common_start is not None else None,
                       state=result['state'], reason=result.get('reason'), stop_reason=result.get('stop_reason'),
                       elapsed_seconds=result.get('elapsed_seconds'), peak_rss_mb=result.get('peak_rss_mb'),
                       ortools_calls=result.get('ortools_calls'), highest_verified_coverage_percent=result.get('highest_verified_coverage_percent'),
                       **{k:chosen.get(k) for k in (*METRICS, 'ring_count', 'decomposition', 'swath_objective', 'route_search')})
            rows.append(row)
            print(path.stem, method, row['state'], row['coverage_percent'], row['score'], flush=True)
        write_results(destination, rows)
        if not args.no_plots and inputs_error is None:
            image = plot_dir/f'{path.stem}.png'
            try:
                plot_comparison(image, field, args.width, results)
            except (ImportError, OSError, RuntimeError, ValueError) as exc:
                print(f'{path.stem} 绘图失败：{exc}', file=sys.stderr, flush=True)
            else:
                print(f'路径对比图已保存到 {image}', flush=True)
    print(f'结果已保存到 {destination}', flush=True)
    return 0


if __name__ == '__main__':
    if len(sys.argv) != 4 or sys.argv[1] != '--worker' or sys.argv[3] not in METHODS:
        raise SystemExit('请使用 test_coverage_all_fields.py 入口')
    worker(Path(sys.argv[2]), sys.argv[3])
