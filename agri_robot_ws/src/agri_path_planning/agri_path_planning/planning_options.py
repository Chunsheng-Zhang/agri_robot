"""Fixed point-turn policy; obsolete strategy and search limits are discarded."""
DEFAULTS={}
# Literature-informed engineering preference, not universal journal constants.
# Rationale and normalization: docs/沿边候选与四目标智能规划.md.
WEIGHTS={'coverage':.60,'overlap':.15,'length':.20,'turns':.05}
LEGACY={'optimization_headland_mode','optimization_search_angle','optimization_weight_coverage',
        'optimization_weight_overlap','optimization_weight_length','optimization_weight_energy',
        'energy_forward','energy_turn','energy_reverse','energy_switch','optimization_min_coverage',
        'optimization_turns','optimization_patterns','optimization_headland_min','optimization_headland_max',
        'optimization_max_candidates','optimization_time_budget'}


def options(value):
    if not isinstance(value,dict):raise ValueError('智能规划配置必须是对象')
    value={k:v for k,v in value.items() if k not in LEGACY}
    if value:raise ValueError('智能规划配置包含未知字段')
    return {}


HYBRID_DEFAULTS = {
    'pca_significance': .35, 'search_time_s': 180.,
    'candidate_budget': 600, 'memory_budget_mb': 256,
}
HYBRID_BOUNDS = {
    'pca_significance': (0, 1), 'search_time_s': (.05, 1800),
    'candidate_budget': (1, 4000), 'memory_budget_mb': (16, 2048),
}


def hybrid_options(value):
    if not isinstance(value, dict):
        raise ValueError('混合规划搜索参数无效')
    overrides = {key: item for key, item in value.items() if key not in ('coordinate_rounds', 'beam_width')}
    if overrides.keys() - HYBRID_DEFAULTS.keys():
        raise ValueError('混合规划搜索参数无效')
    result = {**HYBRID_DEFAULTS, **overrides}
    for key, (lo, hi) in HYBRID_BOUNDS.items():
        number = result[key]
        default = HYBRID_DEFAULTS[key]
        if (type(number) not in (int, float) or not lo <= number <= hi
                or (type(default) is int and type(number) is not int)):
            raise ValueError(f'混合规划搜索参数 {key} 越界')
    return result
