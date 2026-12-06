"""Complete-layout evaluation for tracked-vehicle coverage."""
from collections import Counter, OrderedDict, deque
from dataclasses import dataclass, replace
import hashlib
from itertools import islice
import math
import os
import resource
from time import monotonic

from shapely import wkb
from shapely.geometry import Point, Polygon, mapping
from shapely.ops import nearest_points, unary_union

from agri_base.path_geometry import rotation_envelope
from . import contour
from .entry import EntryConnector
from .hybrid_geometry import (POLICY, Leg, action_statistics, footprint_metrics,
                              planned_footprints, sample_actions, validate_hybrid_path, work_footprint)
from .hybrid_layout import Block, contour_blocks, directions, partition, rows
from .hybrid_route import MAX_ROUTE_BLOCKS, link, route_blocks, route_swaths
from .optimizer import objective_terms
from .planning_options import WEIGHTS, hybrid_options
from .point_turn_planner import StraightRouter


MIN_COVERAGE_PERCENT = 95.0
ROUTE_FINALISTS = 3
GAP_RESERVE = 3


class BudgetReached(Exception):
    pass


class Budget:
    def __init__(self, options, progress):
        self.settings, self.progress = options, progress
        self.start = self.last_stage = monotonic()
        self.base_rss = self.resident()
        self.run_peak = self.base_rss
        self.last_memory_check = -math.inf
        self.stage = 'INITIALIZING'
        self.stage_total = 0
        self.times, self.counts = Counter(), Counter()
        self.count = self.full_calls = self.ortools_calls = self.best_count = 0
        self.last_progress = -math.inf
        self.rejections = []
        self.reserve_for_gaps = False
        self.reserve_for_swaths = False

    @staticmethod
    def rss():
        return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024

    @staticmethod
    def resident():
        try:
            with open('/proc/self/statm', encoding='ascii') as f:
                return int(f.read().split()[1])*os.sysconf('SC_PAGE_SIZE')/1048576
        except (OSError, ValueError, IndexError):
            return Budget.rss()

    def check(self):
        if contour._CANCEL is not None and contour._CANCEL.is_set():
            raise ValueError('智能规划已取消')
        elapsed = monotonic()-self.start
        if elapsed - self.last_progress >= .5:
            self.emit()
        seconds = self.settings['search_time_s']
        reserve = (min(3., seconds * .10) if self.reserve_for_gaps else 0.)
        reserve += min(5., seconds * .15) if self.reserve_for_swaths else 0.
        if elapsed >= seconds - reserve:
            raise BudgetReached('TIME')
        if elapsed-self.last_memory_check >= .05:
            self.last_memory_check = elapsed
            self.run_peak = max(self.run_peak, self.resident())
            if self.run_peak-self.base_rss > self.settings['memory_budget_mb']:
                raise BudgetReached('MEMORY')

    def emit(self):
        self.last_progress = monotonic()-self.start
        if self.progress:
            self.progress(dict(phase=self.stage, evaluated_count=self.count, feasible_count=self.best_count,
                               stage_completed=self.counts[self.stage], stage_total=self.stage_total,
                               elapsed_seconds=self.last_progress))

    def enter(self, stage, total=0):
        now = monotonic()
        self.times[self.stage] += now-self.last_stage
        self.last_stage, self.stage = now, stage
        self.stage_total = total
        self.emit()

    def evaluate(self):
        self.check()
        limit = self.settings['candidate_budget']
        if limit >= 10:
            limit -= ROUTE_FINALISTS if self.reserve_for_swaths else 0
            limit -= GAP_RESERVE if self.reserve_for_gaps else 0
        if self.count >= limit:
            raise BudgetReached('CANDIDATES')
        self.count += 1
        self.counts[self.stage] += 1

    def reject(self, exc, **candidate):
        if len(self.rejections) < 128:
            self.rejections.append({'stage': self.stage, 'reason': str(exc), **candidate})


@dataclass(frozen=True)
class Layout:
    rings: int
    headland: float
    split: float | None
    method: str
    cells: tuple
    features: tuple
    configs: tuple
    blocks: tuple
    perimeter: tuple
    row_distribution: str = 'FIXED'


def optimized_parameters(parameters):
    tool = {'width_m': parameters['operation_width'],
            'depth_m': parameters.get('implement_depth', 0.),
            'offset_x_m': parameters.get('implement_offset_x', 0.),
            'offset_y_m': parameters.get('implement_offset_y', 0.)}
    speeds = (parameters.get('speed', .2), parameters.get('transit_speed', .2),
              min(parameters.get('point_turn_speed', .5), parameters.get('max_angular', 5.)))
    for key, value, lo, hi in [('operation_width', tool['width_m'], .1, 20),
                              ('implement_depth', tool['depth_m'], 0, 20),
                              ('implement_offset_x', tool['offset_x_m'], -20, 20),
                              ('implement_offset_y', tool['offset_y_m'], -20, 20),
                              ('sampling_distance', parameters['sampling_distance'], .02, 1),
                              ('quality_resolution', parameters['quality_resolution'], .01, .5),
                              ('speed', speeds[0], .01, 1), ('transit_speed', speeds[1], .01, 1),
                              ('point_turn_speed', speeds[2], .01, 5)]:
        if type(value) not in (float, int) or not lo <= value <= hi:
            raise ValueError(f'{key} 超出范围')
    return tool, speeds


def score_terms(field, width, coverage, overlap, length, turns):
    terms = objective_terms(coverage, overlap, length, field.area/width,
                            turns, max(1., 2*math.sqrt(field.area)/width))
    return terms, sum(WEIGHTS[k]*v for k,v in terms.items())


def angles_for(cell, settings, variant):
    return directions(cell, settings['pca_significance'] if variant != 'no_significance' else 2.,
                      use_pca=variant != 'no_pca', use_features=variant != 'no_features',
                      fixed_step=15 if variant == 'enumeration' else None)


def candidate_indices(sizes):
    """Visit direction combinations by index sum so each cell varies early."""
    last = [size - 1 for size in sizes]
    remaining = [sum(last)]
    for index in last:
        remaining.append(remaining[-1] - index)

    def combinations(cell, total, prefix):
        if cell == len(last):
            yield prefix
            return
        for index in range(max(0, total-remaining[cell+1]), min(last[cell], total)+1):
            yield from combinations(cell+1, total-index, (*prefix, index))

    if all(sizes):
        for total in range(remaining[0]+1):
            yield from combinations(0, total, ())


def projected_row_band(region, angle):
    sine, cosine = math.sin(angle), math.cos(angle)
    heights = [y*cosine-x*sine for x, y in region.exterior.coords]
    return min(heights), max(heights)


def optimize_hybrid(field_wkb, parameters, progress=None, *, variant='hybrid', boundary_approach=None):
    if variant == 'hybrid':
        from .swath_planner import optimize_swaths

        return optimize_swaths(field_wkb, parameters, progress, boundary_approach=boundary_approach)

    field = wkb.loads(field_wkb)
    if field.geom_type != 'Polygon' or not field.is_valid or field.area < .1:
        raise ValueError('智能混合规划要求有效地块多边形')
    tool, speeds = optimized_parameters(parameters)
    width = tool['width_m']
    rules = hybrid_options(parameters.get('hybrid_search', {}))
    reference = variant in ('fixed', 'longest', 'pca', 'native', 'enumeration', 'features')
    even_rows = not reference and variant not in ('before_courseplay', 'no_even_rows')
    four_entries = not reference and variant not in ('before_courseplay', 'no_four_entries')
    budget = Budget(rules, progress)
    allow_gaps = not reference and variant != 'no_gap'
    refine_swaths = not reference and variant != 'no_swath_order'
    envelope = rotation_envelope(parameters.get('robot_length', .45), parameters['robot_width'],
                                 parameters.get('rotation_safety_margin', .05),
                                 parameters.get('rotation_center_x', 0.), parameters.get('rotation_center_y', 0.))
    clearance = envelope['rotation_radius_m']
    # Mitred erosion is conservative at hole and concave corners, and keeps straight sides.
    safe = field.buffer(-envelope['headland_width_m'], join_style=2)
    components = sorted(contour.pieces(safe), key=lambda p: (-p.area, p.bounds))
    candidates, best, highest_coverage, stopped = [], None, None, None
    outside = []
    unreachable = None
    global_features = None
    layout_cache_hits = 0
    pca_cache = {}
    exact_cache = set()
    finalists = []
    try:
        budget.check()
        if not components:
            raise ValueError('固定安全偏移后没有可通行区域')
        entry = EntryConnector(field, parameters, parameters['entry'], budget.check) if parameters.get('entry') else None
        approach_leg = Leg(*map(tuple, boundary_approach), 'TRANSIT') if boundary_approach is not None else None
        anchor = approach_leg.end if approach_leg else entry.anchor if entry else None
        if anchor is None and parameters.get('start_pose'):
            anchor = tuple(parameters['start_pose'][:2])
            if len(anchor) != 2 or not all(math.isfinite(v) for v in anchor):
                raise ValueError('起始参考位置无效')
            if any(Polygon(ring).covers(Point(anchor)) for ring in field.interiors):
                raise ValueError('起始参考位置位于禁入区')
        work_safe = min(components, key=lambda p: p.distance(Point(anchor))) if anchor else components[0]
        if approach_leg and not work_safe.covers(Point(anchor)):
            raise ValueError('共同接入终点不在车辆安全区域内')
        outside = [p for p in components if p is not work_safe]
        tool_radius = math.hypot(abs(tool['offset_x_m']) + tool['depth_m']/2,
                                 abs(tool['offset_y_m']) + width/2)
        # A disk is an optimistic bound for the tool at any vehicle heading.
        # Inflate its polygonal approximation to keep the unreachable bound conservative.
        unreachable = field.difference(work_safe.buffer(tool_radius/math.cos(math.pi/64), 16))
        router = StraightRouter(work_safe, budget.check)
        first = anchor if approach_leg else tuple(nearest_points(work_safe, Point(anchor))[0].coords[0]) if anchor else None
        start_yaw = (parameters['start_pose'][2] if not entry and parameters.get('start_pose')
                     and len(parameters['start_pose']) == 3 and first == anchor else None)
        if approach_leg:
            start_yaw = approach_leg.yaw
        if start_yaw is not None and not math.isfinite(start_yaw):
            raise ValueError('起始参考航向无效')
        original = Polygon(field.exterior)
        global_features, global_angles = angles_for(field, rules, variant)
        inset = max(envelope['headland_width_m'], width/2-tool['offset_y_m'])
        model_cache = OrderedDict()

        def cell_directions(cell):
            key = cell.wkb
            if variant != 'no_cache' and key in pca_cache:
                return pca_cache[key]
            value = angles_for(cell, rules, variant)
            if variant != 'no_cache' and len(pca_cache) < 128:
                pca_cache[key] = value
            return value

        def cell_block(cell, angle, phase, even_bounds=None):
            nonlocal layout_cache_hits
            key = (cell.wkb, round(angle, 9), phase, even_bounds)
            if variant != 'no_cache' and key in model_cache:
                layout_cache_hits += 1
                model_cache.move_to_end(key)
                return model_cache[key]
            result = rows(cell, angle, phase, width, budget.check,
                          native=phase is None and even_bounds is None, even_bounds=even_bounds)
            if variant != 'no_cache':
                model_cache[key] = result
                if len(model_cache) > 96:
                    model_cache.popitem(last=False)
            return result

        def normalize_blocks(layout, supplements):
            primary = [Block(tuple(replace(leg, cell=i) for leg in group.legs), group.reversible)
                       for i, row_set in enumerate(layout.blocks) for group in row_set.blocks]
            return (*primary, *supplements)

        def finish(layout, supplements=(), *, swath_order=False):
            nonlocal best, highest_coverage
            obstacle_blocks = tuple(block for block in supplements if block.legs[0].kind == 'OBSTACLE')
            edge_blocks = tuple(block for block in supplements if block.legs[0].kind == 'PERIMETER')
            blocks = normalize_blocks(layout, obstacle_blocks)
            perimeter = (*layout.perimeter, *edge_blocks)
            key = (blocks, perimeter, swath_order)
            if variant != 'no_cache' and key in exact_cache:
                return None
            budget.evaluate()
            exact_cache.add(key)
            budget.full_calls += 1
            try:
                router_function = route_swaths if swath_order else route_blocks
                route = router_function(blocks, perimeter, router, first, width*.45, budget, start_yaw,
                                        four_entries=four_entries)
                if approach_leg and route:
                    route[:0] = [approach_leg, *link(router, first, route[0].start)]
                if len(route) > 8000:
                    raise ValueError('混合路径动作数超出执行和记录容量')
                poses, actions = sample_actions(route, parameters['sampling_distance'], *speeds, budget.check)
                validate_hybrid_path(poses, field, envelope, actions, boundary_approach=boundary_approach)
                e = entry.assess(poses[0]) if entry else None
                stats = action_statistics(actions)
                footprints = planned_footprints({'actions':actions,'tool_footprint':tool})
                covered, overlap, _ = footprint_metrics(field, footprints, budget.check)
                c, o = 100*covered.area/field.area, 100*overlap.area/field.area
                eligible = c > MIN_COVERAGE_PERCENT
                terms, score = score_terms(field, width, c, o, stats['length_m'], stats['point_turn_count'])
                current = dict(id=len(candidates)+1, executable=eligible,
                    state='EVALUATED' if eligible else 'REJECTED', mode='TSP',
                    order='SWATH_TSP' if swath_order else 'BLOCK_TSP',
                    variant=0, angle_rad=layout.configs[0][0] if layout.configs else 0.,
                    score=score, objective_terms=terms, weighted_terms={k: WEIGHTS[k]*v for k,v in terms.items()},
                    coverage_percent=c, overlap_percent=o, uncovered_percent=100-c, **stats,
                    working_length_m=stats['work_length_m'], entry_length_m=e['distance_m'] if e else 0.,
                    headland_width_m=layout.headland, ring_count=layout.rings, cell_count=len(layout.cells),
                    work_block_count=sum(len(row_set.blocks) for row_set in layout.blocks),
                    row_distribution=layout.row_distribution,
                    split_angle_rad=layout.split, decomposition=layout.method,
                    direction_mode='PER_CELL' if len(layout.cells)>1 else 'GLOBAL',
                    obstacle_supplements=len(obstacle_blocks), edge_supplements=len(edge_blocks),
                    start=dict(zip(('x','y'), poses[0][:2])), end=dict(zip(('x','y'), poses[-1][:2])))
                if not eligible:
                    current['reason'] = f'规划覆盖率 {c:.4f}%，要求严格大于 {MIN_COVERAGE_PERCENT:g}%'
                candidates.append(current)
                result = (current, poses, actions, layout, e, covered, overlap)
                if highest_coverage is None or c > highest_coverage[0]['coverage_percent']:
                    highest_coverage = result
                if allow_gaps and budget.stage == 'COMPLETE_PATH':
                    budget.reserve_for_gaps = True
                if eligible:
                    budget.best_count += 1
                    if best is None or rank(result) < rank(best):
                        best = result
                    swath_count = sum(len(b.legs) if b.reversible else 1 for b in blocks)
                    if refine_swaths and not swath_order and len(blocks) < swath_count <= MAX_ROUTE_BLOCKS:
                        finalists.append((rank(result), layout, supplements))
                        finalists.sort(key=lambda item: item[0])
                        del finalists[ROUTE_FINALISTS:]
                        budget.reserve_for_swaths = True
                return result
            except (ValueError, RuntimeError) as exc:
                if contour._CANCEL is not None and contour._CANCEL.is_set():
                    raise
                budget.reject(exc, rings=layout.rings, split_rad=layout.split)
                return None

        def rank(result):
            row = result[0]
            return (row['score'], -row['coverage_percent'], row['length_m'])

        def cell_angles(cell, split):
            feature, angles = cell_directions(cell)
            if variant == 'fixed':
                angles = (0.,)
            elif variant == 'pca':
                angles = (feature['angle_rad'],)
            elif variant == 'longest':
                coords = list(cell.exterior.coords)
                a, b = max(zip(coords, coords[1:]), key=lambda pair: math.dist(*pair))
                angles = (math.atan2(b[1]-a[1], b[0]-a[0]) % math.pi,)
            elif variant == 'native':
                import fields2cover as f
                from .point_turn_planner import field_cell

                generator = f.SG_BruteForce()
                generator.setStepAngle(math.pi/180)
                angles = (generator.computeBestAngle(f.OBJ_NSwath(), width, field_cell(cell, f)),)
            elif variant in ('features', 'enumeration'):
                angles = global_angles
            elif split is None:
                angles = (*angles, *global_angles)
            unique = {}
            for angle in angles:
                unique.setdefault(round(angle, 9), angle)
            return feature, tuple(unique.values())

        def even_band(cell, angle, count):
            low, high = projected_row_band(cell, angle)
            if count == 0:
                safe_low, safe_high = projected_row_band(work_safe, angle)
                field_low, field_high = projected_row_band(original, angle)
                low = field_low if abs(low-safe_low) <= 1e-6 else low
                high = field_high if abs(high-safe_high) <= 1e-6 else high
            return low, high

        seen_partitions = set()

        def layouts(core, count, headland, split, perimeter):
            try:
                cells, method = partition(core, split, budget.check)
                if len(cells) > 64:
                    raise ValueError('分区数量超出全局连接预算')
            except (ValueError, RuntimeError) as exc:
                budget.check()
                budget.reject(exc, rings=count, split_rad=split)
                return
            signature = (count, tuple(sorted(cell.normalize().wkb for cell in cells)))
            if signature in seen_partitions:
                return
            seen_partitions.add(signature)
            features, angles = zip(*(cell_angles(cell, split) for cell in cells))
            phase = None if variant == 'native' else .5
            distributions = ('FIXED', 'EVEN') if even_rows else (('NATIVE',) if phase is None else ('FIXED',))
            for indexes in candidate_indices(tuple(map(len, angles))):
                configs = tuple((options[index], phase) for options, index in zip(angles, indexes))
                for distribution in distributions:
                    budget.check()
                    try:
                        blocks = tuple(cell_block(cell, angle, phase, even_band(cell, angle, count)
                                                  if distribution == 'EVEN' else None)
                                       for cell, (angle, _) in zip(cells, configs))
                    except ValueError as exc:
                        budget.check()
                        budget.reject(exc, rings=count, split_rad=split, row_distribution=distribution)
                        continue
                    yield Layout(count, headland, split, method, cells, features, configs,
                                 blocks, perimeter, distribution)

        def candidates_to_evaluate():
            complex_field = bool(field.interiors) or field.convex_hull.area-field.area > max(1e-6, field.area*.005)
            streams = deque()
            partitioned = deque()
            counts = (0, 1) if not reference and variant != 'no_rings' else (0,)
            for count in counts:
                budget.check()
                perimeter = ()
                headland = envelope['headland_width_m']
                if count == 1:
                    boundary = original.buffer(-inset, join_style=2)
                    if not isinstance(boundary, Polygon) or boundary.is_empty:
                        continue
                    if not work_safe.buffer(1e-7).covers(boundary.exterior):
                        continue
                    perimeter = contour_blocks(boundary, work_safe, 'PERIMETER')
                    if len(perimeter) != 1:
                        continue
                    ring = perimeter[0]
                    edges = ring.legs
                    if math.dist(ring.start, ring.end) > 1e-6 or any(
                            math.dist(a.end, b.start) > 1e-6 for a, b in zip(edges, edges[1:])):
                        continue
                    headland = inset + width/2 + max(0., tool['offset_y_m'])
                core = work_safe.intersection(original.buffer(-headland, join_style=2))
                if core.is_empty:
                    continue
                streams.append(layouts(core, count, headland, None, perimeter))
                if complex_field and not reference:
                    largest = max(contour.pieces(core), key=lambda p: p.area)
                    core_angles = cell_directions(largest)[1]
                    for split in dict.fromkeys((*global_angles, *core_angles)):
                        partitioned.append(layouts(core, count, headland, split, perimeter))
            # Visit both whole-field ring choices first, then interleave the rest.
            for stream in tuple(streams):
                yield from islice(stream, 1)
            streams.extend(partitioned)
            while streams:
                stream = streams.popleft()
                layout = next(stream, None)
                if layout is not None:
                    yield layout
                    streams.append(stream)

        def fill_gaps():
            base = best or highest_coverage
            if not base or not allow_gaps:
                return
            selected = []
            holes = [Polygon(ring).buffer(inset, join_style=2) for ring in field.interiors]
            options = []
            for shape in contour.pieces(unary_union(holes)):
                for block in contour_blocks(shape, work_safe, 'OBSTACLE'):
                    options.append(block)
                    options.extend(Block((leg,), False) for leg in block.legs)
            exterior = set()
            if base[3].rings == 0 and variant != 'no_rings':
                for block in contour_blocks(original.buffer(-inset, join_style=2), work_safe, 'PERIMETER'):
                    edges = [Block((leg,), False) for leg in block.legs]
                    exterior.update(edges)
                    options.extend(edges)
            options = list(dict.fromkeys(options))
            while options:
                missing = field.difference(base[-2])
                for block in options.copy():
                    budget.check()
                    options.remove(block)
                    if exterior and exterior.issubset((*selected, block)):
                        continue
                    swath = unary_union([work_footprint(leg, tool) for leg in block.legs])
                    if swath.intersection(missing).area <= max(1e-5, field.area*1e-5):
                        continue
                    result = finish(base[3], (*selected, block))
                    if result is None:
                        continue
                    improves = (result[0]['executable'] and rank(result) < rank(base) if base[0]['executable']
                                else result[0]['coverage_percent'] > base[0]['coverage_percent'])
                    if improves:
                        base = result
                        selected.append(block)
                        break

        budget.enter('COMPLETE_PATH')
        for layout in candidates_to_evaluate():
            finish(layout)
    except BudgetReached as exc:
        stopped = str(exc)
    except ValueError as exc:
        if contour._CANCEL is not None and contour._CANCEL.is_set():
            raise
        budget.reject(exc)
    budget.reserve_for_gaps = False
    if highest_coverage and stopped != 'MEMORY':
        budget.enter('GAP_FILL')
        try:
            fill_gaps()
        except BudgetReached as exc:
            stopped = str(exc) if str(exc) == 'MEMORY' else stopped or str(exc)
    budget.reserve_for_swaths = False
    if finalists and stopped != 'MEMORY':
        budget.enter('SWATH_ORDER')
        try:
            for _, layout, supplements in finalists:
                finish(layout, supplements, swath_order=True)
        except BudgetReached as exc:
            stopped = stopped or str(exc)
    budget.enter('COMPLETE')
    uncovered = sum(p.area for p in outside)
    max_coverage = highest_coverage[0]['coverage_percent'] if highest_coverage else None
    if best:
        reason = ('已返回预算内完成验证的方案' if stopped else
                  '已规划可达工作区，其他安全连通分量已标记' if outside else '已生成混合覆盖路径')
    elif max_coverage is not None:
        prefix = f'达到{stopped}预算，' if stopped else ''
        reason = (f'{prefix}没有满足覆盖率要求的方案。最高已验证覆盖率 {max_coverage:.4f}%，'
                  f'要求严格大于 {MIN_COVERAGE_PERCENT:g}%')
    elif stopped:
        reason = f'达到{stopped}预算，尚无通过完整安全验证的方案'
    else:
        reason = budget.rejections[-1]['reason'] if budget.rejections else '没有通过完整安全验证的混合方案'
    report = dict(schema_version=4, policy=POLICY, strategy='SMART', turn_mode='POINT_TURN',
        state='SUCCEEDED' if best else 'FAILED', reason=reason, selected=best[0] if best else None,
        curve_type='POINT_TURN',
        candidates=candidates, weights=dict(WEIGHTS), search_complete=stopped is None,
        budget_exhausted=stopped is not None, stop_reason=stopped, candidate_limit_enabled=True,
        search_time_limit_enabled=True, evaluated_count=budget.count, search_resolution_m=None,
        final_evaluation='VECTOR_RECTANGULAR_WORK_SWEEP', final_resolution_m=None,
        headland_search=envelope, coverage_constraint_enabled=True, min_coverage_percent=MIN_COVERAGE_PERCENT,
        highest_verified_coverage_percent=max_coverage, allow_reverse=False,
        coverage_objective_enabled=True, full_evaluations=budget.full_calls, ortools_calls=budget.ortools_calls,
        stage_seconds=dict(budget.times), stage_candidates=dict(budget.counts), elapsed_seconds=monotonic()-budget.start,
        peak_rss_mb=budget.rss(), sampled_peak_rss_increase_mb=budget.run_peak-budget.base_rss, search_budget=rules, rejections=budget.rejections,
        layout_cache_hits=layout_cache_hits, unreachable_safe_area_m2=uncovered, global_pca=global_features,
        unreachable_area_lower_bound_m2=unreachable.area if unreachable is not None else field.area,
        normalization={'turn_reference_count':max(1., 2*math.sqrt(field.area)/width),
                       'length_reference_m':field.area/width, 'target_area_m2':field.area})
    if not best:
        return {'points': [], 'metadata': {}, 'optimization': report}
    row, points, actions, layout, entry_metadata, _, _ = best
    cell_metadata = [{'id':i, 'polygon':mapping(cell), 'pca':feature, 'work_angle_rad':config[0],
                      'phase':config[1] if layout.row_distribution != 'EVEN' else None,
                      'row_distribution':layout.row_distribution} for i,(cell,feature,config) in enumerate(
                          zip(layout.cells, layout.features, layout.configs))]
    field_id = parameters.get('field_id') or hashlib.sha256(field_wkb).hexdigest()[:16]
    for action in actions:
        action['field_id'] = field_id
    hybrid = {'safe_geometry':mapping(safe), 'unreachable_geometry':mapping(unary_union(outside)),
              'unreachable_target_lower_bound':mapping(unreachable),
              'unreachable_area_lower_bound_m2':unreachable.area,
              'partition_angle_rad':layout.split, 'decomposition':layout.method,
              'body_geometry':mapping(unary_union(layout.cells)),
              'unreachable_safe_area_m2':uncovered, 'global_pca':global_features,
              'cells':cell_metadata, 'statistics':row, 'implement_state_source':'PLANNED_SIMULATION'}
    metadata = dict(policy=POLICY, policy_version=8, mode='TSP', strategy='SMART', turn_mode='POINT_TURN',
                    rotation_envelope=envelope, entry=entry_metadata, actions=actions, tool_footprint=tool,
                    effective_parameters={'operation_width':width,'evaluation_width':width,
                                          'headland_width':layout.headland,'safe_offset':clearance},
                    hybrid=hybrid)
    return {'points':points, 'metadata':metadata, 'optimization':report}
