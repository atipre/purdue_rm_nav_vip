"""Validate experiment inputs and conservative current-profile geometry before driving."""
import math
from pathlib import Path
import yaml


def load_scenarios(path):
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or data.get('schema_version') != 1 or not isinstance(data.get('scenarios'), list):
        raise ValueError('Expected scenario schema_version=1')
    names = set()
    for item in data['scenarios']:
        name = item.get('id', '')
        if not name or not name.replace('_', '').isalnum() or name in names: raise ValueError('Invalid/duplicate scenario ID')
        names.add(name)
        if item.get('kind') not in ('navigate', 'cancel', 'occupied', 'outside_map'): raise ValueError('Unknown scenario kind')
        for field in ('goal', 'initial_guess'):
            values = item.get(field)
            if not isinstance(values, list) or len(values) != 3 or not all(type(v) in (float, int) and math.isfinite(v) for v in values):
                raise ValueError(f'{name}: invalid {field}')
        if type(item.get('timeout')) not in (float, int) or not math.isfinite(item['timeout']) or item['timeout'] <= 0:
            raise ValueError('Invalid scenario timeout')
        if item['kind'] == 'cancel' and not 0 < item.get('cancel_after', 0) < item['timeout']:
            raise ValueError('Cancellation must precede deadline')
    if not names: raise ValueError('Empty scenario suite')
    return data['scenarios']


def geometry_check(scenario, boxes, footprint, padding=.02):
    """Conservative axis-aligned bounds of rotated footprint; never claims route feasibility."""
    x, y, yaw = scenario['goal']
    points = [(x+math.cos(yaw)*a-math.sin(yaw)*b, y+math.sin(yaw)*a+math.cos(yaw)*b) for a, b in footprint]
    bounds = (min(a for a, b in points)-padding, min(b for a, b in points)-padding,
              max(a for a, b in points)+padding, max(b for a, b in points)+padding)
    colliding = any(bounds[0] <= c and bounds[2] >= a and bounds[1] <= d and bounds[3] >= b for a, b, c, d in boxes)
    outside = bounds[0] <= -10 or bounds[2] >= 10 or bounds[1] <= -10 or bounds[3] >= 10
    if scenario['kind'] in ('navigate', 'cancel') and (colliding or outside):
        raise ValueError(f"{scenario['id']}: goal footprint intersects a wall/unknown; review profile and scenario")
    if scenario['kind'] == 'occupied' and not colliding: raise ValueError('Occupied test must actually overlap geometry')
    if scenario['kind'] == 'outside_map' and not outside: raise ValueError('Outside-map test must be outside the map')
    if 'passage' in scenario:
        p = scenario['passage']; lo, hi = p['lower_y'], p['upper_y']; cross = p['cross_section_x']
        if hi-lo <= bounds[3]-bounds[1]: raise ValueError('Profile is too wide for proposed passage')
        if not any(a <= cross <= c and abs(d-lo) < 1e-8 for a,b,c,d in boxes): raise ValueError('Passage lower boundary changed')
        if not any(a <= cross <= c and abs(b-hi) < 1e-8 for a,b,c,d in boxes): raise ValueError('Passage upper boundary changed')
    return dict(goal_bounds=list(bounds), overlaps_obstacle=colliding, outside_map=outside,
                warning='Static goal/passage checks only, not a validated collision-free route')
