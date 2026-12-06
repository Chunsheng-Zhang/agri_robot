"""Geometry and execution-data contract for mixed straight work and stopped turns."""
from dataclasses import dataclass
import math

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

from agri_base.path_geometry import point_turn_indices, validate_point_turn_path
from .contour import MAX_POINTS, wrap

POLICY = 'HYBRID_COVERAGE'
WORK_TYPES = frozenset(('BODY', 'PERIMETER', 'OBSTACLE'))


@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple
    kind: str
    cell: int | None = None

    @property
    def yaw(self):
        return math.atan2(self.end[1] - self.start[1], self.end[0] - self.start[0])

    @property
    def length(self):
        return math.dist(self.start, self.end)

    def flipped(self):
        return Leg(self.end, self.start, self.kind, self.cell)


def work_footprint(leg, tool):
    """Sweep the entire effective rectangle with constant yaw; turning adds no area."""
    w, depth = tool['width_m'], tool['depth_m']
    x, y = tool['offset_x_m'], tool['offset_y_m']
    ux, uy = math.cos(leg.yaw), math.sin(leg.yaw)
    limits = [(x - depth / 2, y - w / 2), (x + depth / 2 + leg.length, y - w / 2),
              (x + depth / 2 + leg.length, y + w / 2), (x - depth / 2, y + w / 2)]
    return Polygon([(leg.start[0] + a * ux - b * uy, leg.start[1] + a * uy + b * ux)
                    for a, b in limits])


def footprint_metrics(field, footprints, check=lambda: None):
    """Exact polygon areas covered at least once and at least twice."""
    footprints = tuple(footprints)
    covered = unary_union(footprints)
    # Spatial indexing prevents quadratic intersection work on disjoint swaths.
    from shapely.strtree import STRtree
    tree = STRtree(footprints)
    indexes = {id(g): i for i, g in enumerate(footprints)}
    repeated = []
    for i, shape in enumerate(footprints):
        check()
        for hit in tree.query(shape):
            j = int(hit) if isinstance(hit, (int, np.integer)) else indexes[id(hit)]
            if j > i:
                overlap = shape.intersection(footprints[j])
                if overlap.area > 0:
                    repeated.append(overlap)
    overlap = unary_union(repeated)
    return covered.intersection(field), overlap.intersection(field), covered.difference(field).area


def grid_hits(grid, footprint):
    """Indices of representative points in a footprint, including clipped cells."""
    x0, y0, x1, y1 = footprint.bounds
    h = grid.resolution
    rows = np.arange(max(0, int((y0-grid.y0)/h)), min(grid.ny, int((y1-grid.y0)/h)+1))
    cols = np.arange(max(0, int((x0-grid.x0)/h)), min(grid.nx, int((x1-grid.x0)/h)+1))
    ids = (rows[:, None] * grid.nx + cols).ravel()
    ids = ids[grid.weights[ids] > 0]
    try:
        import shapely
        contains = shapely.intersects_xy(footprint, grid.x[ids], grid.y[ids])
    except AttributeError:  # Shapely 1.8 on Humble
        prepared = prep(footprint)
        contains = np.fromiter((prepared.covers(Point(grid.x[i], grid.y[i])) for i in ids),
                               dtype=bool, count=len(ids))
    return ids[contains]


def grid_footprints(grid, footprints):
    counts = np.zeros(len(grid.weights), dtype=np.uint32)
    for footprint in footprints:
        counts[grid_hits(grid, footprint)] += 1
    return counts


def sample_actions(legs, spacing, work_speed, transit_speed, turn_speed, check):
    points, actions = [], []
    for leg in legs:
        check()
        if leg.length <= 1e-6:
            continue
        yaw = leg.yaw
        if not points:
            points.append((*leg.start, yaw))
        elif math.dist(points[-1][:2], leg.start) > 1e-6:
            raise ValueError('混合路径动作不连续')
        else:
            angle = wrap(yaw - points[-1][2])
            if abs(angle) > 1e-3:
                add_action(actions, 'TURN', None, len(points)-1, len(points),
                           points[-1], (*points[-1][:2], yaw), 0., math.copysign(turn_speed, angle))
                points.append((*points[-1][:2], yaw))
        start = len(points)-1
        count = max(1, math.ceil(leg.length/spacing))
        if start + count >= MAX_POINTS:
            raise ValueError('混合路径超出跟踪接口采样容量')
        for i in range(1, count+1):
            xy = leg.end if i == count else tuple(a + (b-a)*i/count for a, b in zip(leg.start, leg.end))
            points.append((*xy, yaw))
        add_action(actions, leg.kind, leg.cell, start, len(points)-1, points[start], points[-1],
                   work_speed if leg.kind in WORK_TYPES else transit_speed, 0.)
    return points, actions


def add_action(actions, kind, cell, start, end, a, b, linear, angular):
    actions.append({'id': len(actions)+1, 'type': kind, 'cell_id': cell,
                    'start_index': start, 'end_index': end, 'start': a, 'end': b,
                    'linear_mps': linear, 'angular_radps': angular, 'implement_on': kind in WORK_TYPES})


def validate_actions(points, actions):
    """Check the saved actions against each sampled position and orientation."""
    if not actions or not points:
        raise ValueError('混合路径缺少动作或路径点')
    cursor, turns = 0, 0
    for i, action in enumerate(actions, 1):
        end = action['end_index']
        kind = action['type']
        if (action['id'] != i or action['start_index'] != cursor or type(end) is not int
                or not cursor < end < len(points) or action['implement_on'] is not (kind in WORK_TYPES)):
            raise ValueError('混合路径动作索引或机具状态无效')
        a, b = points[cursor], points[end]
        for pose, saved in ((a, action['start']), (b, action['end'])):
            if (len(saved) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in saved)
                    or math.dist(pose[:2], saved[:2]) > 1e-6 or abs(wrap(pose[2]-saved[2])) > 1e-6):
                raise ValueError('混合路径动作与路径点不一致')
        v, omega = action['linear_mps'], action['angular_radps']
        if not all(math.isfinite(value) for value in (v, omega)):
            raise ValueError('混合路径速度无效')
        angle = wrap(b[2]-a[2])
        if kind == 'TURN':
            if (end != cursor+1 or math.dist(a[:2], b[:2]) > 1e-6 or abs(angle) <= 1e-3
                    or v != 0 or angle*omega <= 0 or abs(omega) > 5):
                raise ValueError('原地转向动作无效')
            turns += 1
        elif kind in WORK_TYPES or kind == 'TRANSIT':
            leg = Leg(a[:2], b[:2], kind)
            if (leg.length <= 1e-6 or not 0 < v <= 1 or omega != 0
                    or abs(wrap(leg.yaw-a[2])) > .001001
                    or any(abs(wrap(p[2]-leg.yaw)) > .001001 for p in points[cursor+1:end+1])
                    or not LineString([a[:2], b[:2]]).buffer(1e-6).covers(
                        LineString([p[:2] for p in points[cursor:end+1]]))):
                raise ValueError('混合路径直行动作无效')
        else:
            raise ValueError('未知混合路径动作')
        cursor = end
    if cursor != len(points)-1 or turns != len(point_turn_indices(points)):
        raise ValueError('混合路径未完整表达运动或转向')


def validate_boundary_approach(field, envelope, start, anchor):
    """Check the reference line of a straight, offline boundary entry."""
    approach = LineString([start, anchor])
    if field.exterior.distance(Point(start)) > 1e-7 or not field.buffer(1e-7).covers(approach):
        raise ValueError('边界接入中心线超出地块或没有从外边界起步')
    clearance = envelope['rotation_radius_m'] - 1e-7
    if any(approach.distance(Polygon(hole)) < clearance for hole in field.interiors):
        raise ValueError('边界接入段距禁入区过近')


def validate_hybrid_path(points, field, envelope, actions, *, boundary_approach=None):
    validate_actions(points, actions)
    if boundary_approach is not None:
        # Only the first straight approach has no measured clearance outside the field.
        start, anchor = boundary_approach
        first = actions[0]
        if (first['type'] != 'TRANSIT' or math.dist(first['start'][:2], start) > 1e-7
                or math.dist(first['end'][:2], anchor) > 1e-7):
            raise ValueError('路径缺少指定的边界接入段')
        validate_boundary_approach(field, envelope, start, anchor)
        if len(actions) < 2:
            raise ValueError('边界接入后没有安全区行驶段')
        # The approach supplies the incoming leg for a turn at the anchor.
        # The clipped track starts at its outgoing pose to keep that turn internal to the full track.
        index = actions[1]['end_index'] if actions[1]['type'] == 'TURN' else first['end_index']
        points = points[index:]
    validate_point_turn_path(points, field, envelope)
    line = LineString([p[:2] for p in points])
    # GEOS round buffers approximate arcs. Verify Euclidean clearance separately.
    if not field.covers(line) or field.boundary.distance(line) < envelope['rotation_radius_m'] - 1e-7:
        raise ValueError('混合路径未通过矩形整体的完整旋转圆扫掠净空校验')


def planned_footprints(planning):
    tool = planning['tool_footprint']
    footprints, previous = [], None
    for action in planning['actions']:
        if action['implement_on']:
            leg = Leg(tuple(action['start'][:2]), tuple(action['end'][:2]), action['type'])
            if (previous is not None and math.dist(previous.end, leg.start) <= 1e-6
                    and abs(wrap(previous.yaw-leg.yaw)) <= 1e-9):
                previous = Leg(previous.start, leg.end, previous.kind)
            else:
                if previous is not None:
                    footprints.append(work_footprint(previous, tool))
                previous = leg
        elif previous is not None:
            footprints.append(work_footprint(previous, tool))
            previous = None
    if previous is not None:
        footprints.append(work_footprint(previous, tool))
    return footprints


def action_statistics(actions):
    work = transit = angle = duration = 0.
    turns = switches = 0
    on = False
    for action in actions:
        active = action['implement_on']
        switches += active != on
        on = active
        if action['type'] == 'TURN':
            change = abs(wrap(action['end'][2] - action['start'][2]))
            duration += change/abs(action['angular_radps'])
            angle += change
            turns += 1
        else:
            distance = math.dist(action['start'][:2], action['end'][:2])
            duration += distance/action['linear_mps']
            if active:
                work += distance
            else:
                transit += distance
    return {'length_m': work+transit, 'work_length_m': work, 'transit_length_m': transit,
            'point_turn_count': turns, 'turn_angle_rad': angle, 'estimated_time_s': duration,
            'implement_switch_count': switches + int(on)}
