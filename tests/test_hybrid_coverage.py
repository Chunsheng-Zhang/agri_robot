"""Executable mixed coverage and shared backend geometry contracts."""
import json
import math

import pytest
from shapely.geometry import LineString, Polygon, box

from agri_base.path_geometry import directed_poses, motion_signature
from agri_backend.coverage_path_order import path_display
from agri_backend.coverage_quality import evaluate_hybrid
from agri_path_planning.hybrid import Budget, candidate_indices, optimize_hybrid
from agri_path_planning.hybrid_geometry import (Leg, footprint_metrics, planned_footprints,
    sample_actions, validate_actions, validate_hybrid_path)
from agri_path_planning.hybrid_layout import Block, directions, partition, rows
from agri_path_planning.hybrid_route import route_blocks
from agri_path_planning.planning_options import hybrid_options
from agri_path_planning.point_turn_planner import StraightRouter
from agri_path_planning.saved_path import read_saved_path


def parameters(**changes):
    return {**dict(robot_width=.2, robot_length=.45, rotation_safety_margin=.05,
                   operation_width=1., sampling_distance=.15, quality_resolution=.12,
                   generate_decomp=True), **changes}


def test_arc_length_pca_ignores_vertex_density_and_recognizes_square():
    a = box(0, 0, 10, 2)
    b = Polygon([(0,0), (.001,0), (.02,0), (.03,0), (10,0), (10,2), (0,2)])
    pa,_ = directions(a, .35)
    pb,_ = directions(b, .35)
    assert math.cos(2*(pa['angle_rad']-pb['angle_rad'])) == pytest.approx(1)
    assert pa['significance'] > .8
    assert directions(box(0,0,3,3),.35)[0]['significance'] < 1e-8


def test_rectangular_offset_and_closed_transfers_have_known_areas():
    tool = dict(width_m=1., depth_m=.2, offset_x_m=.5, offset_y_m=.7)
    route = [Leg((0,0),(4,0),'BODY'), Leg((4,0),(4,2),'TRANSIT'), Leg((4,2),(0,2),'BODY')]
    poses, actions = sample_actions(route,.15,.2,.3,.5,lambda:None)
    validate_actions(poses, actions)
    footprints = planned_footprints({'actions': actions, 'tool_footprint': tool})
    assert len(footprints) == 2
    assert footprints[0].bounds == pytest.approx((.4,.2,4.6,1.2))
    assert footprints[1].bounds == pytest.approx((-.6,.8,3.6,1.8))
    covered, overlap, outside = footprint_metrics(box(-10,-10,10,10), footprints)
    assert overlap.area == pytest.approx(3.2*.4)
    assert covered.area == pytest.approx(8.4-overlap.area)
    assert outside == 0
    assert {a['type'] for a in actions if a['implement_on']} == {'BODY'}
    assert sum(a['type']=='TURN' for a in actions) == 2
    actions[2]['implement_on'] = True
    with pytest.raises(ValueError):
        validate_actions(poses, actions)


def test_native_partition_keeps_hole_and_area():
    pytest.importorskip('fields2cover')
    field = Polygon(box(0,0,16,12).exterior,[box(5,4,7,7).exterior])
    cells,method = partition(field, 0., lambda:None)
    assert method in ('BCD','TRAPEZOIDAL')
    assert len(cells) > 1 and sum(cell.area for cell in cells) == pytest.approx(field.area,abs=1e-4)
    assert all(cell.intersection(box(5,4,7,7)).area < 1e-7 for cell in cells)


@pytest.mark.parametrize(('depth', 'length', 'triggers'), [
    (4.5, 7., False), (5., 6., False), (5., 7., True),
])
def test_edge_gap_thresholds_measure_inward_width_and_continuous_length(depth, length, triggers):
    from agri_path_planning.edge_gaps import edge_gaps

    field = box(0., 0., 30., 20.)
    covered = field.difference(box(10., 0., 10.+length, depth))
    runs = list(edge_gaps(field, covered, 6., lambda: None))
    assert bool(runs) == triggers
    if triggers:
        assert len(runs) == 1 and sum(leg.length for leg in runs[0]) == pytest.approx(length)


@pytest.mark.parametrize(('length', 'accepted'), [(0.2, False), (.85, False), (3., False), (3.1, True)])
def test_supplements_require_more_than_three_widths_after_trimming(monkeypatch, length, accepted):
    from agri_path_planning import edge_gaps
    from agri_path_planning.cell_routing import ROW_VERTEX_CLEARANCE_M

    width = 1.
    field = box(0,0,30,20)
    gap = Leg((2.,0.), (2.+length+2*ROW_VERTEX_CLEARANCE_M,0.), 'PERIMETER')
    monkeypatch.setattr(edge_gaps, 'edge_gaps', lambda *_: iter([[gap]]))
    tool = dict(width_m=width, depth_m=0., offset_x_m=0., offset_y_m=0.)
    segments, runs = edge_gaps.supplement_edges(field, [field], [], tool, .1, lambda: None)
    assert runs == 1
    assert bool(segments) is accepted
    if accepted:
        assert segments[0].length == pytest.approx(length)


def test_regular_field_prefers_longest_edge_and_includes_supplements_in_the_single_tsp():
    f = pytest.importorskip('fields2cover')
    from agri_path_planning.point_turn_planner import field_cell
    from agri_path_planning.swath_planner import swath_angles

    width = .6
    result = optimize_hybrid(box(0., 0., 30., 12.2).wkb, parameters(operation_width=width))
    report = result['optimization']
    assert report['state'] == 'SUCCEEDED', report['reason']
    selected, cell = report['selected'], report['cell_directions'][0]
    from shapely.geometry import shape
    polygon = shape(cell['polygon'])
    angles = swath_angles(polygon, cell['pca'])
    assert len(angles) == 363 and len(set(angles)) < len(angles)
    generator = f.SG_BruteForce()
    native = field_cell(polygon, f)
    assert cell['swath_count'] == min(generator.generateSwaths(a, width, native).size() for a in angles)
    assert cell['angle_source'] == 'EDGE'
    assert cell['rectangle_test']['regular']
    assert cell['angle_tie_policy'] == 'LONGEST_EDGE_FIRST'
    assert cell['selected_angle_deg'] == pytest.approx(math.degrees(angles[361]))
    assert report['stage_candidates']['NSWATH_ANGLES'] == 363
    assert list(report['stage_seconds'])[-3:] == ['GAP_FILL', 'SWATH_ORDER', 'COMPLETE_PATH']
    assert report['ortools_calls'] == report['full_evaluations'] == len(report['candidates']) == 1
    actions = result['metadata']['actions']
    assert selected['ring_count'] == 0 and selected['edge_supplements'] > 0
    assert sum(a['type']=='PERIMETER' for a in actions) == selected['edge_supplements']
    assert sum(a['implement_on'] for a in actions) == selected['swath_count']
    display = path_display({'planning': result['metadata']})
    working = [a for a in actions if a['implement_on']]
    assert len(display['rows']) == selected['swath_count']
    for index, (row, action) in enumerate(zip(display['rows'], working), 1):
        assert row['visit'] == index
        assert row['start'] == dict(zip(('x', 'y'), action['start'][:2]))
        assert row['end'] == dict(zip(('x', 'y'), action['end'][:2]))


@pytest.mark.parametrize('regular', [False, True])
@pytest.mark.parametrize('preferred', [360, 361, 362, 17])
def test_nswath_count_precedes_pca_edge_and_grid_tiebreaks(monkeypatch, preferred, regular):
    from collections import defaultdict
    from types import SimpleNamespace
    f = pytest.importorskip('fields2cover')
    from agri_path_planning.native_layouts import partition_cells
    from agri_path_planning.swath_planner import select_swaths

    # Every later candidate ties the first grid minimum. Higher-priority
    # candidates before the preferred one have an extra swath.
    counts = [2] * 363
    counts[17] = 1
    order = [361, 362, 360] if regular else [360, 361, 362]
    if preferred >= 360:
        for index in order[order.index(preferred):]:
            counts[index] = 1
    candidates = []
    for count in counts:
        rows = f.Swaths()
        for y in range(count):
            line = f.LineString()
            line.addPoint(1., float(y+1))
            line.addPoint(4., float(y+1))
            rows.push_back(f.Swath(line, 1.))
        candidates.append(rows)
    stream = iter(candidates)
    monkeypatch.setattr(f, 'SG_BruteForce', lambda: SimpleNamespace(generateSwaths=lambda *_: next(stream)))
    budget = SimpleNamespace(check=lambda: None, counts=defaultdict(int), stage='ANGLES')
    field = box(0, 0, 6, 6) if regular else Polygon([(0,0), (6,0), (4,6), (0,6)])
    prepared = partition_cells(field, 'NONE', None, budget.check)
    _, _, cells = select_swaths(prepared, 1., budget)
    cell = cells[0]
    assert cell['swath_count'] == 1
    assert cell['angle_source'] == ('GRID' if preferred < 360 else 'PCA' if preferred == 360 else 'EDGE')
    from agri_path_planning.swath_planner import swath_angles
    assert cell['selected_angle_deg'] == pytest.approx(math.degrees(swath_angles(prepared['polygons'][0], cell['pca'])[preferred]))


@pytest.mark.parametrize(('field', 'expected'), [
    (box(0,0,20,10), True),
    (box(0,0,10,10), True),
    (Polygon([(0,0),(20,0),(20.05,10),(.1,10)]), True),
    (Polygon([(0,0),(10,0),(20,0),(20,10),(0,10)]), True),
    (Polygon([(0,0),(20,0),(16,10),(0,10)]), False),
    (Polygon([(0,0),(20,0),(20,10),(10,9.99),(0,10)]), False),
    (Polygon(box(0,0,20,10).exterior, [box(5,4,6,5).exterior]), False),
])
def test_rectangle_recognition_is_rotation_invariant_and_excludes_holes_and_concavity(field, expected):
    from shapely.affinity import rotate
    from agri_path_planning.swath_planner import rectangle_features

    for degrees in (0, 37, 120):
        geometry = rotate(field, degrees, origin=(0,0))
        before = geometry.wkb
        assert rectangle_features(geometry)['regular'] is expected
        assert geometry.wkb == before


def test_empty_bcd_cell_keeps_its_geometry_and_does_not_block_other_swaths():
    pytest.importorskip('fields2cover')
    field = Polygon([(0,0), (70,0), (70,27.6), (69,27), (66,30), (0,30)])
    result = optimize_hybrid(field.wkb, parameters(operation_width=3.))
    report = result['optimization']
    assert report['state'] == 'SUCCEEDED', report['reason']
    skipped = set(report['skipped_cell_ids'])
    assert skipped == {2}
    assert report['ortools_calls'] == 1
    assert report['normalization']['target_area_m2'] == field.area
    metadata = result['metadata']
    assert metadata['hybrid']['cells'][2]['work_angle_rad'] is None
    assert all(action['cell_id'] not in skipped for action in metadata['actions'] if action['implement_on'])
    validate_hybrid_path(result['points'], field, metadata['rotation_envelope'], metadata['actions'])


def test_all_empty_bcd_cells_return_no_work_without_calling_tsp():
    pytest.importorskip('fields2cover')
    result = optimize_hybrid(box(0,0,1.5,1.5).wkb, parameters(operation_width=3.))
    report = result['optimization']
    assert report['state'] == 'FAILED' and not result['points']
    assert report['skipped_cell_ids'] == [0]
    assert report['ortools_calls'] == 0


@pytest.mark.parametrize(('with_hole', 'generate_decomp'), [(False, False), (True, False), (True, True)])
def test_selected_path_back_end_and_legacy_tracker_agree(tmp_path, with_hole, generate_decomp):
    pytest.importorskip('fields2cover')
    outer, hole = box(0,0,70,50), box(5,12,9,35)
    field = Polygon(outer.exterior, [hole.exterior]) if with_hole else outer
    result = optimize_hybrid(field.wkb, parameters(operation_width=3., generate_decomp=generate_decomp))
    report = result['optimization']
    assert report['state'] == 'SUCCEEDED', report['reason']
    meta, poses = result['metadata'], result['points']
    validate_hybrid_path(poses,field,meta['rotation_envelope'],meta['actions'])
    assert all(d == 1 for d in directed_poses(poses)[1])
    assert report['selected']['score'] == min(c['score'] for c in report['candidates'] if c['executable'])
    assert {a['type'] for a in meta['actions']} >= {'BODY','TURN','TRANSIT'}
    assert report['selected']['ring_count'] == 0
    assert report['selected']['swath_objective'] == 'NSwath'
    assert report['generate_decomp'] is generate_decomp
    assert ('DECOMPOSITION' in report['stage_seconds']) is generate_decomp
    assert (report['selected']['cell_count'] > 1) is generate_decomp
    assert meta['hybrid']['decomposition'] == ('BCD' if generate_decomp else 'NONE')
    stats, *_ = evaluate_hybrid(field, meta, .12, report['selected']['headland_width_m'])
    assert stats['metrics']['field']['coverage_percent'] == pytest.approx(report['selected']['coverage_percent'])
    assert stats['metrics']['field']['overlap_percent'] == pytest.approx(report['selected']['overlap_percent'])
    if with_hole:
        assert not LineString([p[:2] for p in poses]).intersects(hole)
        assert report['ortools_calls'] > 0
    saved = dict(frame_id='map', projection={'epsg':32650}, planning=meta, motion_signature=motion_signature(poses),
                 points=[dict(zip(('x','y','yaw'), p)) for p in poses])
    archive = tmp_path/'reference.json'
    archive.write_text(json.dumps(saved))
    class Frame:
        identity = {'epsg':32650}
        max_radius = 5000
    _, reloaded = read_saved_path(archive,Frame(),field,.2,expected_envelope=meta['rotation_envelope'])
    assert reloaded == poses
    display = path_display(saved)
    assert display['state'] == 'READY' and display['rows']
    assert len(display['hybrid']['actions']) == len(meta['actions'])


def test_narrow_passage_discloses_unreachable_area_and_keeps_safe_route():
    pytest.importorskip('fields2cover')
    field = Polygon([(0,0),(4,0),(4,2),(8,2),(8,0),(12,0),(12,4),(8,4),
                     (8,2.1),(4,2.1),(4,4),(0,4)])
    result = optimize_hybrid(field.wkb,parameters(start_pose=(10,2,0)))
    report = result['optimization']
    assert report['state']=='SUCCEEDED'
    assert report['unreachable_safe_area_m2'] > 10
    assert report['unreachable_area_lower_bound_m2'] > 10
    assert report['normalization']['target_area_m2'] == field.area
    assert report['highest_verified_coverage_percent'] < 60
    assert '其余安全区域不连通' in report['reason']
    meta = result['metadata']
    assert all(x > 8. for x, _, _ in result['points'])
    validate_hybrid_path(result['points'], field, meta['rotation_envelope'], meta['actions'])


def test_budget_returns_only_verified_candidates():
    pytest.importorskip('fields2cover')
    field, p = box(0,0,12,8), parameters(hybrid_search={'candidate_budget':1})
    failure = optimize_hybrid(field.wkb, p, variant='legacy_hybrid')
    assert not failure['points'] and failure['optimization']['stop_reason'] == 'CANDIDATES'
    assert failure['optimization']['highest_verified_coverage_percent'] <= 95.
    assert failure['optimization']['selected'] is None
    good = optimize_hybrid(field.wkb, parameters(hybrid_search={'candidate_budget':2}), variant='legacy_hybrid')
    report = good['optimization']
    assert report['budget_exhausted'] and report['state']=='SUCCEEDED'
    assert report['evaluated_count'] == 2
    assert report['selected']['coverage_percent'] > 95.
    validate_hybrid_path(good['points'], field, good['metadata']['rotation_envelope'], good['metadata']['actions'])


def test_collinear_continuous_work_does_not_repeat_at_metadata_boundary():
    tool = dict(width_m=1., depth_m=1., offset_x_m=0., offset_y_m=0.)
    poses, actions = sample_actions([Leg((1,1),(3,1),'BODY'), Leg((3,1),(5,1),'PERIMETER')],
                                    .1,.2,.3,.5,lambda:None)
    validate_actions(poses, actions)
    footprints = planned_footprints({'actions': actions, 'tool_footprint': tool})
    covered, repeated, _ = footprint_metrics(box(0,0,6,2), footprints)
    assert covered.area == pytest.approx(5.)
    assert repeated.area == 0


def test_live_implement_simulation_is_off_during_stationary_alignment_and_stale_is_unknown():
    from time import time
    from agri_backend.coverage_map import MapState
    state = MapState.__new__(MapState)
    state.action_ends = [4., 8.]
    state.moving_actions = [{'implement_on':True,'id':1}, {'implement_on':False,'id':3}]
    state.latest_tracking = (time(), dict(state='RUNNING', phase='TRACKING', progress=2.))
    assert state.simulated_implement() == {'on':True,'action_id':1,'source':'PLANNED_SIMULATION'}
    state.latest_tracking[1]['progress'] = 4.5
    assert state.simulated_implement()['on'] is False
    state.latest_tracking = (time(), dict(state='RUNNING', phase='ALIGNING', progress=2.))
    assert state.simulated_implement()['on'] is False
    state.latest_tracking = (time()-5, state.latest_tracking[1])
    assert state.simulated_implement() is None


def test_concave_scan_finishes_each_branch_before_switching():
    pytest.importorskip('fields2cover')
    # Three consecutive scan levels each hit two separated arms, then they merge.
    field = Polygon([(0,0),(4,0),(4,6),(12,6),(12,0),(16,0),(16,10),(0,10)])
    rowset = rows(field, 0., .5, 2., lambda: None)
    assert sorted(len(block.legs) for block in rowset.blocks) == [2,3,3]
    assert sum(len(block.legs) for block in rowset.blocks) == 8
    for block in rowset.blocks:
        centers = [(leg.start[0]+leg.end[0])/2 for leg in block.legs]
        assert len(set(centers)) == 1
        assert all(a.yaw != b.yaw for a,b in zip(block.legs, block.legs[1:]))

    budget = Budget(hybrid_options({}), None)
    legs = route_blocks(rowset.blocks, (), StraightRouter(field, budget.check), None, 1., budget)
    arm_order = [(leg.start[0]+leg.end[0])/2 for leg in legs if leg.kind == 'BODY' and leg.start[1]<6]
    assert arm_order in ([2.]*3+[14.]*3, [14.]*3+[2.]*3)
    assert all(field.buffer(1e-7).covers(LineString([leg.start,leg.end])) for leg in legs)


def test_even_rows_share_remainder_without_expanding_centerline_region():
    pytest.importorskip('fields2cover')
    safe = box(.3, .3, 19.7, 10.1)
    fixed = rows(safe, 0., .5, 3., lambda: None)
    even = rows(safe, 0., .5, 3., lambda: None, even_bounds=(0., 10.4))
    assert [leg.start[1] for leg in fixed.legs] == pytest.approx([1.8, 4.8, 7.8])
    assert [leg.start[1] for leg in even.legs] == pytest.approx([1.5, 3.96666667, 6.43333333, 8.9])
    assert all(safe.covers(LineString([leg.start, leg.end])) for leg in even.legs)

    narrow = rows(box(0., 4., 10., 4.35), 0., .5, 3., lambda: None, even_bounds=(4., 4.35))
    assert len(narrow.legs) == 1
    assert narrow.legs[0].start[1] == pytest.approx(4.175)


def test_four_entries_keep_rows_and_choose_nearer_anchor():
    pytest.importorskip('fields2cover')
    block = Block((Leg((1., 1.), (9., 1.), 'BODY'), Leg((9., 2.), (1., 2.), 'BODY')))
    entries = block.versions(four_entries=True)
    assert {entry.start for entry in entries} == {(1., 1.), (9., 1.), (1., 2.), (9., 2.)}
    original_rows = {frozenset((leg.start, leg.end)) for leg in block.legs}
    assert all({frozenset((leg.start, leg.end)) for leg in entry.legs} == original_rows for entry in entries)
    assert len(Block(block.legs[:1]).versions(four_entries=True)) == 2
    assert len(Block(block.legs, reversible=False).versions(four_entries=True)) == 1

    budget = Budget(hybrid_options({}), None)
    router = StraightRouter(box(0., 0., 10., 3.), budget.check)
    anchor = (9., 1.)
    simple = route_blocks((block,), (), router, anchor, .45, budget, four_entries=False)
    expanded = route_blocks((block,), (), router, anchor, .45, budget)
    assert expanded[0].start == anchor
    assert math.dist(simple[0].start, anchor) == 8.


def test_direction_combinations_keep_every_cell_choice():
    from itertools import product

    result = list(candidate_indices((3, 2, 4)))
    assert result[:4] == [(0, 0, 0), (0, 0, 1), (0, 1, 0), (1, 0, 0)]
    assert sorted(result) == list(product(range(3), range(2), range(4)))


def test_smart_plan_compares_complete_layouts_before_reordering_swaths():
    pytest.importorskip('fields2cover')
    field = box(0., 0., 30., 10.4)
    progress = []
    result = optimize_hybrid(field.wkb, parameters(operation_width=3.), progress.append, variant='legacy_hybrid')
    report = result['optimization']
    assert report['state'] == 'SUCCEEDED', report['reason']
    assert {candidate['row_distribution'] for candidate in report['candidates']} == {'FIXED', 'EVEN'}
    assert report['selected']['score'] == min(c['score'] for c in report['candidates'] if c['executable'])
    assert report['selected']['coverage_percent'] > 95.
    assert {c['ring_count'] for c in report['candidates']} == {0, 1}
    assert len({c['angle_rad'] for c in report['candidates'] if c['ring_count'] == 0}) > 1
    assert all('small_work_block_count' not in c for c in report['candidates'])
    assert {c['order'] for c in report['candidates']} == {'BLOCK_TSP', 'SWATH_TSP'}
    assert list(dict.fromkeys(event['phase'] for event in progress)) == [
        'INITIALIZING', 'COMPLETE_PATH', 'GAP_FILL', 'SWATH_ORDER', 'COMPLETE']
    assert report['full_evaluations'] == report['evaluated_count']
    metadata = result['metadata']
    validate_hybrid_path(result['points'], field, metadata['rotation_envelope'], metadata['actions'])


def test_single_perimeter_ring_is_rejected_if_hole_interrupts_it():
    pytest.importorskip('fields2cover')
    field = Polygon(box(0., 0., 16., 12.).exterior, [box(.7, 4., 2.5, 6.).exterior])
    report = optimize_hybrid(field.wkb, parameters(hybrid_search={'candidate_budget': 4}), variant='legacy_hybrid')['optimization']
    assert {candidate['ring_count'] for candidate in report['candidates']} == {0}


def test_minimum_coverage_rejects_lower_scoring_ineligible_path(monkeypatch):
    pytest.importorskip('fields2cover')
    from agri_path_planning import hybrid

    # This historical weight profile makes the uncovered route score lower on this field.
    monkeypatch.setattr(hybrid, 'WEIGHTS', {'coverage': .4, 'overlap': .25, 'length': .2, 'turns': .15})
    report = optimize_hybrid(box(0., 0., 30., 10.4).wkb, parameters(operation_width=3.),
                             variant='legacy_hybrid')['optimization']
    assert report['selected']['coverage_percent'] > 95.
    assert any(not c['executable'] and c['score'] < report['selected']['score'] for c in report['candidates'])


@pytest.mark.parametrize('coverage', [94.9999, 95.])
def test_current_planner_publishes_safe_paths_at_or_below_95_percent(monkeypatch, coverage):
    pytest.importorskip('fields2cover')
    from agri_path_planning import swath_planner

    field = box(0, 0, 20, 10)
    covered = box(0, 0, coverage / 5, 10)
    monkeypatch.setattr(swath_planner, 'footprint_metrics', lambda *_: (covered, Polygon(), 0.))
    result = optimize_hybrid(field.wkb, parameters())
    report = result['optimization']
    assert not report['coverage_constraint_enabled']
    assert report['highest_verified_coverage_percent'] == pytest.approx(coverage)
    assert result['points'] and report['state'] == 'SUCCEEDED'
    assert report['selected']['coverage_percent'] == pytest.approx(coverage)
    assert report['selected']['executable']


def test_coverage_rejection_summary_keeps_threshold_and_highest_candidate(tmp_path):
    from agri_backend.optimization_results import summary

    paths = tmp_path/'paths'
    paths.mkdir()
    frame = {'epsg': 32650}
    (tmp_path/'run.json').write_text(json.dumps({'projection': frame}))
    (paths/'optimization.json').write_text(json.dumps({
        'schema_version': 4, 'policy': 'HYBRID_COVERAGE', 'strategy': 'SMART', 'frame_id': 'map',
        'projection': frame, 'state': 'FAILED', 'selected': None, 'coverage_constraint_enabled': True,
        'min_coverage_percent': 95., 'highest_verified_coverage_percent': 94.6,
        'candidates': [{'id': 1, 'coverage_percent': 94.6, 'state': 'REJECTED', 'executable': False}],
    }))
    value = summary(tmp_path)
    assert value['state'] == 'FAILED' and value['selected'] is None
    assert value['min_coverage_percent'] == 95. and value['highest_verified_coverage_percent'] == 94.6
    assert value['candidates'][0]['state'] == 'REJECTED'


def test_old_search_filters_are_ignored_on_import_and_planning():
    from agri_backend.missions import CoverageParameters
    from agri_path_planning.planning_options import hybrid_options

    overrides = {'beam_width': 3, 'coordinate_rounds': 2}
    mission = CoverageParameters(hybrid_search=overrides)
    assert mission.hybrid_search == {}
    assert hybrid_options(overrides) == hybrid_options(mission.hybrid_search)

    pytest.importorskip('fields2cover')
    result = optimize_hybrid(box(0,0,70,30).wkb, parameters(operation_width=3., hybrid_search=overrides))
    report = result['optimization']
    assert report['state'] == 'SUCCEEDED'
    assert 'coordinate_rounds' not in report['search_budget']
    assert 'beam_width' not in report['search_budget']
    assert 'COORDINATE_DESCENT' not in report['stage_seconds']
