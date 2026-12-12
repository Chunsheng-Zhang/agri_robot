"""Feature-guided decomposition and fixed-width coverage layouts."""
from dataclasses import dataclass
import math

import numpy as np
from shapely import wkt
from shapely.affinity import rotate
from shapely.geometry import LineString, Point
from shapely.geometry.polygon import orient
from shapely.ops import transform, unary_union

from .cell_routing import snapped, sweep_monotone
from .contour import pieces
from .hybrid_geometry import Leg
from .point_turn_planner import field_cell


def pca_features(field):
    """Sample each boundary at equal arc intervals and use the symmetric eigensolver."""
    pts = []
    for ring in [field.exterior, *field.interiors]:
        n = max(8, min(512, math.ceil(256*ring.length/field.length)))
        pts.extend(tuple(ring.interpolate(i/n, normalized=True).coords[0][:2]) for i in range(n))
    points = np.asarray(pts)
    covariance = np.cov(points, rowvar=False, bias=True)
    eigenvalues, vectors = np.linalg.eigh(covariance)
    pca = math.atan2(*vectors[::-1, -1]) % math.pi
    if min(pca, math.pi-pca) < 1e-10:
        pca = 0.
    q = max(0., float((eigenvalues[1]-eigenvalues[0])/sum(eigenvalues)))
    return {'angle_rad': pca, 'significance': q, 'eigenvalues': eigenvalues[::-1].tolist(),
            'centroid': points.mean(axis=0).tolist()}


def directions(field, significance, use_pca=True, use_features=True, fixed_step=None):
    features = pca_features(field)
    pca, q = features['angle_rad'], features['significance']
    if fixed_step is not None:
        return features, tuple(math.radians(i) for i in range(0, 180, fixed_step))
    angles = [pca, pca+math.pi/2] if use_pca else []
    if use_features:
        rings = [(field.exterior, 5), (field.convex_hull.exterior, 2),
                 (field.minimum_rotated_rectangle.exterior, 2)]
        rings.extend((ring, 2) for ring in field.interiors)
        for ring, count in rings:
            coords = list(ring.coords)
            edges = sorted(zip(coords, coords[1:]), key=lambda p: -math.dist(*p))
            angles.extend(math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in edges[:count])
    step = 45 if use_pca and q >= significance else 30
    angles.extend(math.radians(a) for a in range(0, 180, step))
    unique = []
    for a in angles:
        a %= math.pi
        if all(abs((a-b+math.pi/2) % math.pi-math.pi/2) > math.radians(1) for b in unique):
            unique.append(a)
    return features, tuple(unique)


def partition(work, split_angle, check):
    """Validate native partitions as a set. The seams do not erode the work area."""
    import fields2cover as f
    if split_angle is None:
        return tuple(pieces(work)), 'NONE'
    parts = []
    method = 'BCD'
    for cell in pieces(work):
        check()
        local = snapped(rotate(cell, -split_angle, origin=(0, 0), use_radians=True))
        if not local.is_valid:
            raise ValueError('分区旋转后几何无效')
        if sweep_monotone(local, check):
            parts.append(cell)
            continue
        source = f.Cells(field_cell(orient(local), f))
        for label, factory in (('BCD', f.DECOMP_Boustrophedon), ('TRAPEZOIDAL', f.DECOMP_TrapezoidalDecomp)):
            check()
            splitter = factory()
            splitter.setSplitAngle(0.)
            result = splitter.decompose(source)
            cells = [snapped(transform(lambda x, y, z=None: (x, y), wkt.loads(result.getGeometry(i).exportToWkt())))
                     for i in range(result.size())]
            if not cells or any(not p.is_valid or p.area <= 0 or not sweep_monotone(p, check) for p in cells):
                continue
            merged = unary_union(cells)
            tolerance = max(2e-6, local.length*2e-6)
            if merged.symmetric_difference(local).area > tolerance or sum(p.area for p in cells)-merged.area > tolerance:
                continue
            parts.extend(rotate(p, split_angle, origin=(0, 0), use_radians=True).intersection(cell) for p in cells)
            if label != 'BCD':
                method = label
            break
        else:
            raise ValueError('Fields2Cover分区未通过完整性或扫描单调校验')
    polygons = tuple(p for shape in parts for p in pieces(shape) if p.area > 1e-9)
    if not polygons or work.difference(unary_union(polygons)).area > max(2e-6, work.length*2e-6):
        raise ValueError('分区遗漏主体作业区域')
    return polygons, method


@dataclass(frozen=True)
class Block:
    legs: tuple
    reversible: bool = True

    @property
    def start(self):
        return self.legs[0].start

    @property
    def end(self):
        return self.legs[-1].end

    def versions(self, *, four_entries=False):
        if not self.reversible:
            return (self,)
        reverse = Block(tuple(leg.flipped() for leg in reversed(self.legs)), False)
        if not four_entries or len(self.legs) == 1:
            return self, reverse
        opposite = Block(tuple(leg.flipped() for leg in self.legs), False)
        return self, reverse, opposite, Block(tuple(reversed(self.legs)), False)


@dataclass(frozen=True)
class CellRows:
    blocks: tuple

    @property
    def legs(self):
        return tuple(leg for block in self.blocks for leg in block.legs)


def group_scan_rows(levels, check):
    """Continue a work block only through a one-to-one adjacent cut.

    At a split or merge, each branch becomes a separate TSP block. In
    particular, disconnected stretches at the same scan level are never
    treated as consecutive rows of the same block.
    """
    if all(len(row) == 1 for row in levels):
        return [[row[0] for row in levels]]
    groups = []
    previous = []
    for row in levels:
        check()
        matches = []
        followers = [0] * len(previous)
        for a, b in row:
            neighbors = [i for i, (left, right, _) in enumerate(previous)
                         if min(right, b.getX()) - max(left, a.getX()) > 1e-6]
            matches.append(neighbors)
            for i in neighbors:
                followers[i] += 1
        current = []
        for (a,b), neighbors in zip(row, matches):
            if len(neighbors) == 1 and followers[neighbors[0]] == 1:
                group = previous[neighbors[0]][2]
            else:
                group = len(groups)
                groups.append([])
            groups[group].append((a,b))
            current.append((a.getX(), b.getX(), group))
        previous = current
    return groups


def even_row_positions(center_min, center_max, target_min, target_max, width):
    """Place the outer rows against the target strip, within the safe center band."""
    lower, upper = center_min + 1e-6, center_max - 1e-6
    middle = (center_min + center_max) / 2
    if lower >= upper:
        return (middle,)
    first = max(lower, target_min + width / 2)
    last = min(upper, target_max - width / 2)
    if first >= last:
        return (min(upper, max(lower, (target_min + target_max) / 2)),)
    gaps = max(1, math.ceil((last - first) / width - 1e-9))
    if gaps >= 1500:
        raise ValueError('单分区作业行数量超过几何容量')
    return tuple(first + (last - first) * i / gaps for i in range(gaps + 1))


def rows(cell, angle, phase, width, check, native=False, *, even_bounds=None):
    """Clip scan lines with Fields2Cover and keep contiguous row order."""
    import fields2cover as f
    local = rotate(cell, -angle, origin=(0, 0), use_radians=True)
    x0, y0, x1, y1 = local.bounds
    cos, sin = math.cos(angle), math.sin(angle)
    def xy(point):
        return (point.getX()*cos-point.getY()*sin, point.getX()*sin+point.getY()*cos)
    polygon = field_cell(orient(local), f)
    spacing = width
    if native:
        generator = f.SG_BruteForce()
        layout = generator.generateSwaths(0., width, polygon)
        levels = {}
        for i in range(layout.size()):
            swath = layout.at(i).clone()
            levels.setdefault(round(swath.startPoint().getY(), 8), []).append(swath)
    else:
        if even_bounds is not None:
            positions = even_row_positions(y0, y1, *even_bounds, width)
            if len(positions) > 1:
                spacing = positions[1] - positions[0]
        else:
            first = y0 + phase*width if phase >= 0 else y1 + phase*width
            if phase < 0:
                first -= math.floor((first-y0)/width)*width
            if first >= y1-1e-6:
                first = (y0+y1)/2
            n = max(1, math.ceil((y1-first-1e-6)/width))
            if n > 1500:
                raise ValueError('单分区作业行数量超过几何容量')
            positions = (max(y0+1e-6, first+i*width) for i in range(n))
        levels = {}
        for level in positions:
            check()
            line = f.LineString()
            line.addPoint(x0-1, level)
            line.addPoint(x1+1, level)
            segments = f.Swaths()
            segments.append(line, polygon, width)
            if segments.size():
                levels[level] = [segments.at(j).clone() for j in range(segments.size())]
    cuts = []
    previous_level = None
    for level, swaths in sorted(levels.items()):
        if previous_level is not None and level-previous_level > spacing*1.5:
            cuts.append([])
        previous_level = level
        pairs = [tuple(sorted((swath.startPoint(), swath.endPoint()), key=lambda p: p.getX()))
                 for swath in swaths]
        cuts.append(sorted((p for p in pairs if p[0].distance(p[1]) > 1e-5),
                           key=lambda p: p[0].getX()))
    groups = group_scan_rows(cuts, check)
    blocks = tuple(Block(tuple(Leg(xy(a), xy(b), 'BODY') if i%2 == 0 else Leg(xy(b), xy(a), 'BODY')
                               for i,(a,b) in enumerate(group))) for group in groups if group)
    if not blocks:
        raise ValueError('分区没有可作业的直线')
    return CellRows(blocks)


def contour_blocks(contour, safe, role):
    """Clip ordered boundary edges; transfer between surviving pieces is non-work."""
    blocks = []
    clip_region = safe.buffer(1e-7)
    for ring in (orient(p).exterior for p in pieces(contour)):
        points = list(ring.coords)
        if role == 'OBSTACLE':
            points.reverse()
        legs = []
        for a, b in zip(points, points[1:]):
            # Keep the exact offset where rounding of the overlay differs by microns.
            clipped = clip_region.intersection(LineString([a, b]))
            lines = [clipped] if clipped.geom_type == 'LineString' else getattr(clipped, 'geoms', ())
            line = LineString([a, b])
            sections = []
            for part in lines:
                if part.geom_type != 'LineString' or part.length < 1e-4:
                    continue
                ends = [part.coords[0], part.coords[-1]]
                ends.sort(key=lambda p: line.project(Point(p)))
                sections.append(tuple(ends))
            sections.sort(key=lambda p: line.project(Point(p[0])))
            legs.extend(Leg(tuple(u), tuple(v), role) for u,v in sections)
        if legs:
            blocks.append(Block(tuple(legs), False))
    return tuple(blocks)
