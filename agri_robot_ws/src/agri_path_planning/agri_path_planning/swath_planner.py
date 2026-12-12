"""Select NSwath angles for the whole field or its BCD cells, then route once."""
import hashlib
import math

from shapely import wkb
from shapely.geometry import LineString, Point, Polygon, mapping
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep

from agri_base.path_geometry import rotation_envelope
from .cell_routing import identify_swaths
from . import contour
from .edge_gaps import GAP_WIDTH_RATIO, MIN_SUPPLEMENT_LENGTH_RATIO, supplement_edges
from .entry import EntryConnector
from .hybrid import Budget, BudgetReached, optimized_parameters, score_terms
from .hybrid_geometry import (POLICY, Leg, action_statistics, footprint_metrics, planned_footprints,
                              sample_actions, validate_hybrid_path)
from .hybrid_layout import pca_features
from .hybrid_route import link
from .native_layouts import partition_cells
from .native_route import depot_is_distinct, native_legs, plan_native_route
from .planning_options import WEIGHTS, hybrid_options
from .point_turn_planner import StraightRouter


RECTANGLE_MIN_AREA_RATIO = .98
RECTANGLE_MAX_ANGLE_ERROR_DEG = 3.


def rectangle_features(cell):
    """Recognize convex four-sided fields, allowing small survey deviations."""
    tolerance = max(1e-6, math.hypot(cell.bounds[2]-cell.bounds[0],
                                   cell.bounds[3]-cell.bounds[1]) * 1e-4)
    outline = cell.simplify(tolerance, preserve_topology=True)
    points = list(outline.exterior.coords)[:-1]
    area_ratio = cell.area / cell.minimum_rotated_rectangle.area
    result = dict(regular=False, area_ratio=area_ratio,
                  min_area_ratio=RECTANGLE_MIN_AREA_RATIO,
                  max_angle_error_deg=RECTANGLE_MAX_ANGLE_ERROR_DEG,
                  simplification_tolerance_m=tolerance)
    if (cell.interiors or len(points) != 4
            or cell.convex_hull.area-cell.area > max(1e-8, cell.area*1e-10)):
        return result
    angles = [math.atan2(b[1]-a[1], b[0]-a[0]) for a,b in zip(points, points[1:]+points[:1])]
    corner_errors = [abs(abs((angles[i]-angles[i-1]+math.pi) % math.tau-math.pi)-math.pi/2)
                     for i in range(4)]
    parallel_errors = [abs((angles[i]-angles[i+2]+math.pi/2) % math.pi-math.pi/2)
                       for i in range(2)]
    error = math.degrees(max(*corner_errors, *parallel_errors))
    result.update(angle_error_deg=error,
                  regular=area_ratio >= RECTANGLE_MIN_AREA_RATIO and error <= RECTANGLE_MAX_ANGLE_ERROR_DEG)
    return result


def swath_angles(cell, pca):
    """Keep the order of the original grid, including ties and repeated angles."""
    coords = list(cell.exterior.coords)
    edges = sorted(zip(coords, coords[1:]), key=lambda pair: -math.dist(*pair))[:2]
    return [*(i * (math.pi/180) for i in range(360)), pca['angle_rad'],
            *(math.atan2(b[1]-a[1], b[0]-a[0]) % math.tau for a,b in edges)]


def select_swaths(prepared, width, budget):
    import fields2cover as f

    generator, objective = f.SG_BruteForce(), f.OBJ_NSwath()
    rows_by_cell, body, metadata = [], [], []
    for cell_id, polygon in enumerate(prepared['polygons']):
        native = prepared['cells'].getGeometry(cell_id)
        features = pca_features(polygon)
        rectangle = rectangle_features(polygon)
        priority_order = (361, 362, 360) if rectangle['regular'] else (360, 361, 362)
        priorities = {index: rank for rank, index in enumerate(priority_order)}
        tie_policy = 'LONGEST_EDGE_FIRST' if rectangle['regular'] else 'PCA_FIRST'
        angles = swath_angles(polygon, features)
        best = None
        for i, angle in enumerate(angles):
            budget.check()
            budget.counts[budget.stage] += 1
            rows = generator.generateSwaths(angle, width, native)
            score = objective.computeCost(rows)
            # Geometry decides the tiebreak only after minimizing swath count.
            priority = priorities.get(i, 3)
            key = score, priority
            if score > 0 and (best is None or key < best[0]):
                best = key, angle, i, rows
        if best is None:
            rows_by_cell.append(f.Swaths())
            metadata.append(dict(id=cell_id, polygon=mapping(polygon), pca=features,
                                 rectangle_test=rectangle, angle_tie_policy=tie_policy,
                                 work_angle_rad=None, angle_count=len(angles), swath_count=0))
            continue
        _, angle, index, rows = best
        metadata.append(dict(id=cell_id, polygon=mapping(polygon), pca=features,
                             rectangle_test=rectangle, angle_tie_policy=tie_policy,
                             work_angle_rad=angle % math.pi, selected_angle_deg=math.degrees(angle),
                             angle_source=('GRID' if index < 360 else 'PCA' if index == 360 else 'EDGE'),
                             angle_count=len(angles), swath_count=rows.size(), row_distribution='NATIVE'))
        rows_by_cell.append(rows)
        for row in rows:
            a, b = row.startPoint(), row.endPoint()
            body.append(Leg((a.getX(), a.getY()), (b.getX(), b.getY()), 'BODY', cell_id))
    return rows_by_cell, body, metadata


def prepare_route(partition, rows_by_cell, supplements, width, check):
    import fields2cover as f

    count_by_cell = [rows.size() for rows in rows_by_cell]
    kinds = {}
    for leg in supplements:
        check()
        rows = rows_by_cell[leg.cell]
        kinds[leg.cell, rows.size()] = leg.kind
        line = f.LineString()
        line.addPoint(*leg.start)
        line.addPoint(*leg.end)
        rows.push_back(f.Swath(line, width))
    generated = f.SwathsByCells()
    for rows in rows_by_cell:
        generated.emplace_back(rows)
    prepared = identify_swaths(partition, generated, check, allow_empty_cells=True)
    row_id = 0
    for cell, rows in enumerate(rows_by_cell):
        row_id += count_by_cell[cell]
        for i in range(count_by_cell[cell], rows.size()):
            prepared['expected'][row_id]['kind'] = kinds[cell, i]
            row_id += 1
    return prepared


def optimize_swaths(field_wkb, parameters, progress=None, *, boundary_approach=None):
    field = wkb.loads(field_wkb)
    if field.geom_type != 'Polygon' or not field.is_valid or field.area < .1:
        raise ValueError('智能规划要求有效的地块多边形')
    tool, speeds = optimized_parameters(parameters)
    width = tool['width_m']
    generate_decomp = parameters.get('generate_decomp', False)
    if not isinstance(generate_decomp, bool):
        raise ValueError('是否分区须为布尔值')
    decomposition = 'BCD' if generate_decomp else 'NONE'
    split_angle = 0. if generate_decomp else None
    rules = hybrid_options(parameters.get('hybrid_search', {}))
    budget = Budget(rules, progress)
    envelope = rotation_envelope(parameters.get('robot_length', .45), parameters['robot_width'],
                                 parameters.get('rotation_safety_margin', .05),
                                 parameters.get('rotation_center_x', 0.), parameters.get('rotation_center_y', 0.))
    inset = envelope['headland_width_m']
    safe = field.buffer(-inset, join_style=2)
    components = sorted(contour.pieces(safe), key=lambda p: (-p.area, p.bounds))
    global_pca = pca_features(field)
    outside, unreachable = [], field
    row = points = actions = entry_metadata = None
    cells, supplements, gap_runs = [], [], 0
    skipped_cell_ids = []
    stopped = None
    try:
        budget.check()
        if not components:
            raise ValueError('固定安全偏移后没有可通行区域')
        entry = EntryConnector(field, parameters, parameters['entry'], budget.check) if parameters.get('entry') else None
        approach = Leg(*map(tuple, boundary_approach), 'TRANSIT') if boundary_approach is not None else None
        anchor = approach.end if approach else entry.anchor if entry else (parameters.get('start_pose') or ())[:2]
        if anchor and (len(anchor) != 2 or not all(math.isfinite(value) for value in anchor)):
            raise ValueError('起始参考位置无效')
        if anchor and any(Polygon(ring).covers(Point(anchor)) for ring in field.interiors):
            raise ValueError('起始参考位置位于禁入区')
        work_safe = min(components, key=lambda p: p.distance(Point(anchor))) if anchor else components[0]
        if approach and not work_safe.covers(Point(anchor)):
            raise ValueError('共同接入终点不在车辆安全区域内')
        outside = [part for part in components if part is not work_safe]
        tool_radius = math.hypot(abs(tool['offset_x_m']) + tool['depth_m']/2,
                                 abs(tool['offset_y_m']) + width/2)
        unreachable = field.difference(work_safe.buffer(tool_radius/math.cos(math.pi/64), 16))
        if generate_decomp:
            budget.enter('DECOMPOSITION')
        partition = partition_cells(work_safe, decomposition, split_angle, budget.check)
        budget.enter('NSWATH_ANGLES', total=363 * len(partition['polygons']))
        rows, body, cells = select_swaths(partition, width, budget)
        budget.enter('GAP_FILL')
        supplements, gap_runs = supplement_edges(field, partition['polygons'], body, tool, inset, budget.check)
        budget.counts['GAP_FILL'] = len(supplements)
        planned_cells = {leg.cell for leg in (*body, *supplements)}
        skipped_cell_ids = [cell['id'] for cell in cells if cell['id'] not in planned_cells]
        prepared = prepare_route(partition, rows, supplements, width, budget.check)

        budget.enter('SWATH_ORDER')
        budget.ortools_calls += 1
        # The native solver can use an entry as a depot when it is distinct
        # from the work vertices. Its return leg is stripped by the wrapper.
        depot = tuple(nearest_points(work_safe, Point(anchor))[0].coords[0]) if anchor else None
        if depot is not None and not depot_is_distinct(prepared, depot):
            depot = None
        # The snapped routing endpoints can lie a fraction of a micrometre
        # beyond the planning inset. Also apply the final Euclidean clearance.
        safe_cover = prep(work_safe.buffer(1e-6))
        boundary = field.boundary
        clearance = envelope['rotation_radius_m'] - 1e-7

        def direct_connection(a, b):
            line = LineString((a, b))
            return safe_cover.covers(line) and boundary.distance(line) >= clearance

        _, route = plan_native_route(prepared, budget.check, entry_anchor=depot,
                                     direct_connection_check=direct_connection)
        budget.counts['SWATH_ORDER'] = 1
        legs = native_legs(prepared, route)
        if approach:
            router = StraightRouter(work_safe, budget.check)
            legs[:0] = [approach, *link(router, approach.end, legs[0].start)]

        budget.enter('COMPLETE_PATH')
        budget.evaluate()
        budget.full_calls += 1
        points, actions = sample_actions(legs, parameters['sampling_distance'], *speeds, budget.check)
        validate_hybrid_path(points, field, envelope, actions, boundary_approach=boundary_approach)
        entry_metadata = entry.assess(points[0]) if entry else None
        stats = action_statistics(actions)
        footprints = planned_footprints({'actions': actions, 'tool_footprint': tool})
        covered, overlap, _ = footprint_metrics(field, footprints, budget.check)
        coverage, repeat = (100 * shape.area / field.area for shape in (covered, overlap))
        terms, score = score_terms(field, width, coverage, repeat, stats['length_m'], stats['point_turn_count'])
        angle = cells[body[0].cell]['work_angle_rad'] if body else supplements[0].yaw % math.pi
        budget.best_count = 1
        row = dict(id=1, executable=True, state='EVALUATED',
                   mode='TSP', order='SWATH_TSP', variant=0, angle_rad=angle,
                   coverage_percent=coverage, overlap_percent=repeat, uncovered_percent=100-coverage,
                   score=score, objective_terms=terms, weighted_terms={k: WEIGHTS[k]*v for k,v in terms.items()},
                   **stats, working_length_m=stats['work_length_m'],
                   entry_length_m=approach.length if approach else entry_metadata['distance_m'] if entry_metadata else 0.,
                   headland_width_m=inset, ring_count=0, cell_count=len(cells), row_distribution='NATIVE',
                   decomposition=decomposition, split_angle_rad=split_angle,
                   direction_mode='PER_CELL' if len(cells)>1 else 'GLOBAL',
                   swath_objective='NSwath', swath_count=len(prepared['expected']), route_search='AUTOMATIC',
                   route_seed=route['native_seed'], connection_policy=route['connection_policy'],
                   native_tsp=route['native_tsp'],
                   body_swath_count=len(body), edge_supplements=sum(leg.kind=='PERIMETER' for leg in supplements),
                   obstacle_supplements=sum(leg.kind=='OBSTACLE' for leg in supplements),
                   gap_runs=gap_runs, start=dict(zip(('x','y'), points[0][:2])),
                   end=dict(zip(('x','y'), points[-1][:2])))
        reason = '已生成并验证可达区路径，其余安全区域不连通' if outside else '已生成并验证原生条带排序路径'
    except BudgetReached as exc:
        stopped = str(exc)
        reason = f'达到 {stopped} 预算，尚无经过完整评价的路线'
    except (IndexError, RuntimeError, ValueError) as exc:
        if contour._CANCEL is not None and contour._CANCEL.is_set():
            raise
        budget.reject(exc)
        reason = str(exc)

    budget.enter('COMPLETE')
    gap_rule = dict(width_m=width*GAP_WIDTH_RATIO, length_m=width, mode='INWARD_BOUNDARY_NORMAL',
                    min_segment_length_m=width*MIN_SUPPLEMENT_LENGTH_RATIO,
                    strict=True, qualifying_runs=gap_runs, generated_segments=len(supplements))
    report = dict(schema_version=4, policy=POLICY,
                  planner='BCD_NSWATH_TSP' if generate_decomp else 'NSWATH_TSP', strategy='SMART',
                  generate_decomp=generate_decomp,
                  state='SUCCEEDED' if row else 'FAILED', reason=reason, selected=row,
                  turn_mode='POINT_TURN', curve_type='POINT_TURN', candidates=[row] if row else [],
                  weights=dict(WEIGHTS), search_complete=stopped is None, budget_exhausted=stopped is not None,
                  stop_reason=stopped, candidate_limit_enabled=True, search_time_limit_enabled=True,
                  evaluated_count=budget.count, search_resolution_m=None,
                  final_evaluation='VECTOR_RECTANGULAR_WORK_SWEEP', final_resolution_m=None,
                  headland_search=envelope, coverage_constraint_enabled=False,
                  highest_verified_coverage_percent=row['coverage_percent'] if row else None, allow_reverse=False,
                  coverage_objective_enabled=True, full_evaluations=budget.full_calls,
                  ortools_calls=budget.ortools_calls, stage_seconds=dict(budget.times),
                  stage_candidates=dict(budget.counts), elapsed_seconds=budget.last_progress,
                  peak_rss_mb=budget.rss(), search_budget=rules, rejections=budget.rejections,
                  unreachable_safe_area_m2=sum(p.area for p in outside), global_pca=global_pca,
                  unreachable_area_lower_bound_m2=unreachable.area, edge_gap_rule=gap_rule,
                  cell_directions=cells, skipped_cell_ids=skipped_cell_ids,
                  normalization=dict(length_reference_m=field.area/width, target_area_m2=field.area,
                                     turn_reference_count=max(1., 2*math.sqrt(field.area)/width)))
    if not row:
        return {'points': [], 'metadata': {}, 'optimization': report}
    field_id = parameters.get('field_id') or hashlib.sha256(field_wkb).hexdigest()[:16]
    for action in actions:
        action['field_id'] = field_id
    hybrid = dict(safe_geometry=mapping(safe), unreachable_geometry=mapping(unary_union(outside)),
                  unreachable_target_lower_bound=mapping(unreachable),
                  unreachable_area_lower_bound_m2=unreachable.area,
                  unreachable_safe_area_m2=report['unreachable_safe_area_m2'],
                  partition_angle_rad=split_angle, decomposition=decomposition, body_geometry=mapping(work_safe),
                  global_pca=global_pca, cells=cells, statistics=row, edge_gap_rule=gap_rule,
                  implement_state_source='PLANNED_SIMULATION')
    metadata = dict(policy=POLICY, policy_version=8, mode='TSP', strategy='SMART', turn_mode='POINT_TURN',
                    rotation_envelope=envelope, entry=entry_metadata, actions=actions, tool_footprint=tool,
                    effective_parameters=dict(operation_width=width, evaluation_width=width,
                                              headland_width=inset, safe_offset=envelope['rotation_radius_m']),
                    hybrid=hybrid)
    return {'points': points, 'metadata': metadata, 'optimization': report}
