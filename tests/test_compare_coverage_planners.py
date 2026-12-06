import json
from pathlib import Path
import sys

import pytest
from shapely.geometry import LineString, Point, Polygon, box

from agri_base.path_geometry import rotation_envelope
from agri_path_planning.hybrid_geometry import Leg, sample_actions, validate_boundary_approach

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from compare_coverage_planners import (METRICS, comparison_approach, comparison_region, current_plan, evaluate, native_best,
                                       native_regions, plot_comparison, write_results)


def test_comparison_uses_only_work_legs_for_coverage():
    field = box(0., 0., 10., 10.)
    envelope = rotation_envelope(.45, .2, .05)
    actions_input = [Leg((1., 2.), (9., 2.), 'BODY'), Leg((9., 2.), (9., 6.), 'TRANSIT'),
                     Leg((9., 6.), (1., 6.), 'BODY')]
    points, actions = sample_actions(actions_input, .5, .2, .2, .5, lambda: None)
    tool = dict(width_m=1., depth_m=0., offset_x_m=0., offset_y_m=0.)
    result = evaluate(field, points, actions, envelope, tool, lambda: None)
    assert result['coverage_percent'] == pytest.approx(16.)
    assert result['overlap_percent'] == 0.
    assert result['transit_length_m'] == pytest.approx(4.)
    assert result['length_m'] == pytest.approx(20.)
    assert result['point_turn_count'] == 2


def test_native_headland_candidates_use_native_offsets_and_remain_safe():
    pytest.importorskip('fields2cover')
    field = box(0., 0., 60., 36.)
    envelope = rotation_envelope(.45, .2, .05)
    safe = field.buffer(-envelope['headland_width_m'], join_style=2)
    regions = list(native_regions(field, safe, envelope, 6., 2))
    assert [row[0] for row in regions] == [0, 1, 2]
    assert regions[0][1].equals(safe)
    assert regions[1][1].bounds == pytest.approx((6., 6., 54., 30.))
    assert regions[2][1].bounds == pytest.approx((12., 12., 48., 24.))
    for _, _, rings in regions:
        assert all(leg.kind == 'PERIMETER' and safe.covers(LineString([leg.start, leg.end]))
                   for ring in rings for leg in ring.legs)


def test_both_planners_start_at_the_shared_coordinate_and_score_the_approach():
    pytest.importorskip('fields2cover')
    field = box(0., 0., 36., 18.)
    parameters = dict(robot_length=.45, robot_width=.2, rotation_safety_margin=.05,
                      operation_width=3., sampling_distance=.25, quality_resolution=.1,
                      hybrid_search={'candidate_budget': 8, 'search_time_s': 10})
    approach = comparison_approach(field, parameters)
    start, anchor = approach
    _, safe = comparison_region(field, parameters)
    assert field.exterior.covers(Point(start))
    assert safe.contains(Point(anchor))
    current = current_plan(field, parameters, boundary_approach=approach)
    native = native_best(field, parameters, 10, 4, 1, 1, boundary_approach=approach)
    for report in (current, native):
        assert report['state'] == 'SUCCEEDED', report['reason']
        first = report['actions'][0]
        assert first['start'][:2] == start
        assert first['end'][:2] == anchor
        assert first['type'] == 'TRANSIT' and not first['implement_on']
        assert report['selected']['transit_length_m'] > 0
    assert current['actions'][0]['start'] == native['actions'][0]['start']


def test_boundary_approach_still_requires_clearance_from_forbidden_areas():
    field = Polygon(box(0., 0., 12., 8.).exterior, [box(4., 1., 6., 3.).exterior])
    envelope = rotation_envelope(.45, .2, .05)
    with pytest.raises(ValueError, match='距禁入区过近'):
        validate_boundary_approach(field, envelope, (3.85, 0.), (3.85, 4.))


@pytest.mark.parametrize('generate_decomp', [None, False, True])
def test_current_comparison_respects_web_decomposition_default_and_selection(generate_decomp):
    pytest.importorskip('fields2cover')
    from agri_backend.missions import CoverageParameters

    field = Polygon(box(0, 0, 70, 50).exterior, [box(5, 12, 9, 35).exterior])
    parameters = dict(operation_width=3., robot_width=.2, robot_length=.45,
                      rotation_safety_margin=.05, sampling_distance=.25, quality_resolution=.05)
    if generate_decomp is not None:
        parameters['generate_decomp'] = generate_decomp
    web = CoverageParameters(**parameters)
    report = current_plan(field, parameters)
    assert report['state'] == 'SUCCEEDED', report['reason']
    assert report['generate_decomp'] is web.generate_decomp
    assert report['selected']['decomposition'] == ('BCD' if web.generate_decomp else 'NONE')
    assert (report['selected']['cell_count'] > 1) is web.generate_decomp


def test_comparison_plot_shows_each_planners_elapsed_time(monkeypatch, tmp_path):
    pytest.importorskip('matplotlib')
    from matplotlib.figure import Figure

    titles = []
    monkeypatch.setattr(Figure, 'savefig', lambda self, *_args, **_kwargs:
                        titles.extend(ax.get_title() for ax in self.axes))
    selected = dict(coverage_percent=96., overlap_percent=2., length_m=20., point_turn_count=1, score=.15)
    plot_comparison(tmp_path/'field.png', box(0, 0, 3, 3), 1., {
        'current': dict(elapsed_seconds=1.25, selected=selected, common_start_xy=(1., 1.),
                        actions=[dict(type='BODY', start=(1., 1.), end=(2., 1.))]),
        'fields2cover': dict(state='FAILED', elapsed_seconds=4.9, common_start_xy=(1., 1.)),
    })
    assert 'Planning time: 1.25 s' in titles[0]
    assert 'Planning time: 4.90 s' in titles[1]


def test_summary_counts_success_and_scores_only_matched_fields(tmp_path):
    def row(field, method, state, score):
        return dict(field=field, method=method, state=state, elapsed_seconds=1.,
                    **{key: score for key in METRICS})

    write_results(tmp_path, [row('a', 'current', 'SUCCEEDED', .2), row('a', 'fields2cover', 'FAILED', None),
                             row('b', 'current', 'SUCCEEDED', .3), row('b', 'fields2cover', 'SUCCEEDED', .25)])
    summary = json.loads((tmp_path / 'summary.json').read_text())
    assert summary['paired_fields'] == ['b']
    assert summary['status']['fields2cover'] == {'FAILED': 1, 'SUCCEEDED': 1}
    assert summary['paired_means']['current']['score'] == .3
    assert summary['paired_wins'] == {'current': 0, 'fields2cover': 1, 'tie': 0}
