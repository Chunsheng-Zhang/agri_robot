"""Detect continuous edge gaps using the normal to each physical boundary edge."""
import math

from shapely.affinity import affine_transform
from shapely.geometry import LineString, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

from .cell_routing import ROW_VERTEX_CLEARANCE_M
from .hybrid_geometry import Leg, work_footprint


GAP_WIDTH_RATIO = .75
MIN_SUPPLEMENT_LENGTH_RATIO = 3.
GEOMETRY_TOLERANCE_M = 1e-7


def geometry_parts(geometry):
    if not geometry.is_empty:
        if hasattr(geometry, 'geoms'):
            for part in geometry.geoms:
                yield from geometry_parts(part)
        else:
            yield geometry


def direction_neutral_footprint(leg, tool):
    forward = work_footprint(leg, tool)
    if tool['offset_x_m'] or tool['offset_y_m']:
        return forward.intersection(work_footprint(leg.flipped(), tool))
    return forward


def edge_gaps(field, covered, width, check):
    """Return runs of intervals with an uncovered inward normal longer than 0.75 W."""
    field = orient(field, sign=1.)
    target = field.buffer(GEOMETRY_TOLERANCE_M)
    depth = GAP_WIDTH_RATIO * width + GEOMETRY_TOLERANCE_M
    for kind, ring in [('PERIMETER', field.exterior), *(('OBSTACLE', r) for r in field.interiors)]:
        runs = []
        for a, b in zip(ring.coords, list(ring.coords)[1:]):
            check()
            length = math.dist(a, b)
            if length <= GEOMETRY_TOLERANCE_M:
                continue
            ux, uy = (b[0]-a[0])/length, (b[1]-a[1])/length
            nx, ny = -uy, ux
            strip = Polygon([a, b, (b[0]+nx*depth, b[1]+ny*depth),
                             (a[0]+nx*depth, a[1]+ny*depth)])
            blocked = strip.difference(target).union(strip.intersection(covered))
            projected = affine_transform(blocked, (ux, uy, nx, ny,
                                   -(ux*a[0]+uy*a[1]), -(nx*a[0]+ny*a[1])))
            spans = sorted((g.bounds[0], g.bounds[2]) for g in geometry_parts(projected))
            cursor = 0.
            for lo, hi in [*spans, (length, length)]:
                end = min(lo, length)
                if end - cursor > GEOMETRY_TOLERANCE_M:
                    start_xy = (a[0]+ux*cursor, a[1]+uy*cursor) if cursor else a
                    end_xy = (a[0]+ux*end, a[1]+uy*end) if end < length else b
                    gap = Leg(start_xy, end_xy, kind)
                    if runs and math.dist(runs[-1][-1].end, start_xy) <= GEOMETRY_TOLERANCE_M:
                        runs[-1].append(gap)
                    else:
                        runs.append([gap])
                cursor = max(cursor, hi)
        if len(runs) > 1 and math.dist(runs[-1][-1].end, runs[0][0].start) <= GEOMETRY_TOLERANCE_M:
            runs[0] = runs.pop() + runs[0]
        yield from (run for run in runs if sum(g.length for g in run) > width + GEOMETRY_TOLERANCE_M)


def supplement_edges(field, cells, body, tool, safe_offset, check):
    width = tool['width_m']
    covered = unary_union([direction_neutral_footprint(leg, tool) for leg in body])
    segments = []
    runs = list(edge_gaps(field, covered, width, check))
    offset = max(safe_offset + ROW_VERTEX_CLEARANCE_M, width/2)
    for run in runs:
        for gap in run:
            nx, ny = -math.sin(gap.yaw), math.cos(gap.yaw)
            start, end = gap.start, gap.end
            line = LineString([(x+nx*offset, y+ny*offset) for x, y in (start, end)])
            inner = [(x+nx*width*GAP_WIDTH_RATIO, y+ny*width*GAP_WIDTH_RATIO) for x, y in (end, start)]
            band = Polygon([start, end, *inner]).intersection(field)
            for cell_id, cell in enumerate(cells):
                check()
                for part in geometry_parts(cell.intersection(line)):
                    trim = ROW_VERTEX_CLEARANCE_M
                    if part.geom_type != 'LineString' or part.length <= 3*trim:
                        continue
                    a = part.interpolate(trim).coords[0]
                    b = part.interpolate(part.length-trim).coords[0]
                    leg = Leg(a, b, gap.kind, cell_id)
                    if leg.length <= MIN_SUPPLEMENT_LENGTH_RATIO * width + GEOMETRY_TOLERANCE_M:
                        continue
                    area = direction_neutral_footprint(leg, tool)
                    # A strongly offset tool has no common footprint. Use the possible
                    # footprint to place the segment and evaluate the actual heading later.
                    possible = area if not area.is_empty else work_footprint(leg, tool).union(
                        work_footprint(leg.flipped(), tool))
                    if possible.intersection(band).difference(covered).area > 1e-8:
                        segments.append(leg)
                        covered = covered.union(area)
    return segments, len(runs)
