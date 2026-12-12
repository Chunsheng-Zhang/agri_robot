"""Route work blocks or individual swaths through safe connections."""
from functools import lru_cache
import math

from .contour import wrap
from .hybrid_geometry import Leg
from .hybrid_layout import Block


MAX_ROUTE_BLOCKS = 96


def link(router, a, b):
    points = router.route(a, b)
    return [Leg(u, v, 'TRANSIT') for u, v in zip(points, points[1:])
            if math.dist(u, v) > 1e-6]


def route_swaths(blocks, perimeter, router, anchor, turn_price, budget, start_yaw=None, *, four_entries=True):
    swaths = tuple(Block((leg,), True) for block in blocks if block.reversible for leg in block.legs)
    fixed = tuple(block for block in blocks if not block.reversible)
    return route_blocks((*swaths, *fixed), perimeter, router, anchor, turn_price, budget, start_yaw,
                        four_entries=four_entries)


def route_blocks(blocks, perimeter, router, anchor, turn_price, budget, start_yaw=None, *, four_entries=True):
    """Use native TSP for block order, then choose the entry of each ordered block."""
    import fields2cover as f

    @lru_cache(maxsize=4096)
    def transfer(a, b, before, after):
        route = link(router, a, b)
        yaws = [angle for angle in (before, *(leg.yaw for leg in route), after) if angle is not None]
        turns = sum(abs(wrap(v-u)) > 1e-3 for u,v in zip(yaws, yaws[1:]))
        return sum(leg.length for leg in route) + turns * turn_price

    # Keep the TSP graph at two orientations per block. The ordered-state
    # search can afford all four entries without growing the quadratic graph.
    versions = [block.versions() for block in blocks]
    size = len(blocks)
    first_ring = perimeter[0].legs[0] if perimeter else None
    if size > 1:
        if size > MAX_ROUTE_BLOCKS:
            raise ValueError('作业区块超过全局路线图容量')
        graph = f.Graph2D()
        nodes = [f.Point(float(i), 0.) for i in range(size+1)]
        # Register in order: native OR-Tools uses the last registered node as depot.
        for node in nodes[1:]:
            graph.addDirectedEdge(nodes[0], node, 0)
        for i in range(size):
            budget.check()
            for j in range(size):
                if i != j:
                    c = min(transfer(a.end, b.start, a.legs[-1].yaw, b.legs[0].yaw)
                            for a in versions[i] for b in versions[j])
                    graph.addDirectedEdge(nodes[i], nodes[j], round(1000*c))
            entry = min(transfer(anchor, a.start, start_yaw, a.legs[0].yaw) for a in versions[i]) if anchor else 0.
            exit_cost = min(transfer(a.end, first_ring.start, a.legs[-1].yaw, first_ring.yaw)
                            for a in versions[i]) if first_ring else 0.
            graph.addDirectedEdge(nodes[-1], nodes[i], round(1000*entry))
            graph.addDirectedEdge(nodes[i], nodes[-1], round(1000*exit_cost))
        budget.check()
        budget.ortools_calls += 1
        order = list(f.RP_RoutePlannerBase().computeBestRoute(graph, False, 1, False))
        if sorted(order) != list(range(size)):
            raise ValueError('全局路线没有完整访问全部作业区块')
    else:
        order = list(range(size))

    def entry_transfer(a, b, before, after):
        try:
            return transfer(a, b, before, after)
        except ValueError:
            budget.check()  # propagate cancellation and exhausted budgets
            if not four_entries:
                raise
            return math.inf

    states = [(0., ())]
    for i in order:
        next_states = []
        for block in blocks[i].versions(four_entries=four_entries):
            budget.check()
            within = 0.
            if four_entries and blocks[i].reversible:
                within = sum(entry_transfer(a.end, b.start, a.yaw, b.yaw)
                             for a, b in zip(block.legs, block.legs[1:]))
            if not math.isfinite(within):
                continue
            cost, chain = min(
                ((cost + (entry_transfer(chain[-1].end, block.start, chain[-1].legs[-1].yaw, block.legs[0].yaw)
                          if chain else entry_transfer(anchor, block.start, start_yaw, block.legs[0].yaw) if anchor else 0.),
                  chain) for cost, chain in states), key=lambda item: item[0])
            if math.isfinite(cost):
                next_states.append((cost + within, (*chain, block)))
        if not next_states:
            raise ValueError('作业区块没有可安全连接的入口组合')
        states = next_states
    def exit_key(item):
        cost, chain = item
        return cost + (entry_transfer(chain[-1].end, first_ring.start, chain[-1].legs[-1].yaw, first_ring.yaw)
                       if chain and first_ring else 0.)

    selected = min(states, key=exit_key)
    if not math.isfinite(exit_key(selected)):
        raise ValueError('作业区块与外围收边之间无法安全连接')
    _, ordered = selected
    legs = []
    for block in (*ordered, *perimeter):
        for leg in block.legs:
            budget.check()
            if legs:
                legs.extend(link(router, legs[-1].end, leg.start))
            legs.append(leg)
    return legs
