"""Keep action, setup, cancellation, collision and measurement outcomes distinct."""
import csv
import json
import math
import statistics
from pathlib import Path


def expectation(kind, result):
    if result.get('attempted', 0) != 1: return 'setup_failure'
    if kind == 'navigate': return 'observed' if result.get('success') is True and result.get('status') == 4 else 'not_observed'
    if kind == 'cancel':
        return 'observed' if result.get('status') == 5 and result.get('cancellation') == 'requested' else 'not_observed'
    # A timeout/cancellation is not evidence that a planner correctly rejected a goal.
    return 'observed' if result.get('status') in (6, 'rejected') and not result.get('cancellation') else 'not_observed'


def trajectory_window(csv_path, goal):
    start, end = goal.get('action_start_simulation_seconds'), goal.get('action_end_simulation_seconds')
    if start is None or end is None or end < start: return dict(samples=0, path_samples=0, rms_path_m=None, max_path_m=None)
    with Path(csv_path).open(newline='') as stream:
        rows = [r for r in csv.DictReader(stream) if start <= float(r['simulation_seconds']) <= end]
    if len({r['epoch'] for r in rows}) > 1: raise ValueError('Trajectory window spans clock epochs')
    moving = [r for r in rows if r['speed_mps'] and float(r['speed_mps']) > .02]
    errors = [float(r['path_distance_m']) for r in moving if r['path_distance_m']]
    if not all(math.isfinite(v) and v >= 0 for v in errors): raise ValueError('Invalid path error data')
    if not all(math.isfinite(float(r[k])) for r in rows for k in ('simulation_seconds','x','y')):
        raise ValueError('Nonfinite physical trajectory')
    if any(float(b['simulation_seconds']) <= float(a['simulation_seconds']) for a,b in zip(rows,rows[1:])):
        raise ValueError('Nonmonotonic trajectory window')
    length = sum(math.hypot(float(b['x'])-float(a['x']), float(b['y'])-float(a['y'])) for a,b in zip(rows, rows[1:])) if len(rows)>=2 else None
    return dict(samples=len(rows), moving_samples=len(moving), path_samples=len(errors),
                path_coverage=len(errors)/len(moving) if moving else None,
                rms_path_m=math.sqrt(sum(v*v for v in errors)/len(errors)) if errors else None,
                max_path_m=max(errors) if errors else None, physical_xy_path_length_m=length,
                method='Moving (>0.02 m/s) physical samples inside action interval vs causal global polyline; max age 5 sim s')


def summarize(trials):
    groups = {}
    for trial in trials:
        key = '|'.join(str(trial.get(k, 'unknown')) for k in ('controller', 'stress', 'scenario', 'localization'))
        group = groups.setdefault(key, dict(trials=0, setup_failures=0, attempted_goals=0, successful_actions=0,
                                           expected_outcomes=0, collision_measured_trials=0, collision_free_trials=0,
                                           stop_confirmed_trials=0, diagnostic_passes=0, measurements={}))
        group['trials'] += 1
        result = trial.get('goal', {})
        attempted = result.get('attempted') == 1
        group['setup_failures'] += not attempted; group['attempted_goals'] += attempted
        group['successful_actions'] += result.get('success') is True
        group['expected_outcomes'] += trial.get('expectation') == 'observed'
        group['collision_measured_trials'] += result.get('collision_measurement_ready') is True
        group['collision_free_trials'] += result.get('collision_free') is True
        group['stop_confirmed_trials'] += result.get('stop_confirmed') is True
        group['diagnostic_passes'] += trial.get('diagnostic_pass') is True
        for name, value in {
            'time_to_result_sim_s': result.get('simulation_seconds'),
            'final_xy_error_m': result.get('final_xy_error_m'),
            'final_yaw_error_rad': result.get('final_yaw_error_rad'),
            'moving_path_rms_m': trial.get('trajectory', {}).get('rms_path_m'),
            'localization_rms_xy_m': trial.get('localization_metrics', {}).get('rms_xy_m'),
        }.items():
            if type(value) in (int, float) and math.isfinite(value):
                group['measurements'].setdefault(name, []).append(value)
    for g in groups.values():
        g['action_success_rate'] = g['successful_actions']/g['attempted_goals'] if g['attempted_goals'] else None
        g['warning'] = 'Cancellation/rejection scenarios intentionally do not succeed; unknown collision metrics are not zero'
        g['measurements'] = {name: dict(samples=len(values), mean=statistics.mean(values),
                                       median=statistics.median(values), maximum=max(values))
                             for name,values in g['measurements'].items()}
    return dict(groups=groups, warning='Descriptive results, not agreed performance acceptance or proof of controller superiority')


def save_json(path, value):
    with Path(path).open('x') as stream: json.dump(value, stream, indent=2, allow_nan=False); stream.write('\n')


def localization_window(csv_path, goal):
    start, end = goal.get('action_start_simulation_seconds'), goal.get('action_end_simulation_seconds')
    if start is None or end is None: return dict(samples=0, rms_xy_m=None, rms_yaw_rad=None)
    with Path(csv_path).open(newline='') as stream:
        rows = [r for r in csv.DictReader(stream) if start <= float(r['simulation_seconds']) <= end]
    if len({r['epoch'] for r in rows}) > 1: raise ValueError('Localization window spans clock epochs')
    result = dict(samples=len(rows), rms_xy_m=None, rms_yaw_rad=None,
                  expected_samples_approx=max(0, int((end-start)*10)),
                  method='Matched same-time TF/physical errors inside action interval; includes stationary samples')
    for key, name in [('xy_error_m','xy_m'), ('yaw_error_rad','yaw_rad')]:
        values = [float(row[key]) for row in rows]
        if not all(math.isfinite(v) and v >= 0 for v in values): raise ValueError('Invalid localization errors')
        result['rms_'+name] = math.sqrt(sum(v*v for v in values)/len(values)) if values else None
        result['max_'+name] = max(values) if values else None
    result['maximum_sample_gap_s'] = max((float(b['simulation_seconds'])-float(a['simulation_seconds']) for a,b in zip(rows,rows[1:])), default=None)
    return result


def write_trial_csv(path, trials):
    fields = ['scenario','controller','stress','seed','localization','expectation','diagnostic_pass',
              'status','success','collisions','collision_free','stop_confirmed','simulation_seconds',
              'final_xy_error_m','final_yaw_error_rad','moving_path_rms_m','localization_rms_xy_m','error']
    with Path(path).open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields); writer.writeheader()
        for trial in trials:
            row = {key:trial.get(key) for key in fields}
            row.update({key:trial.get('goal',{}).get(key) for key in
                        ('status','success','collisions','collision_free','stop_confirmed','simulation_seconds','final_xy_error_m','final_yaw_error_rad')})
            row['moving_path_rms_m'] = trial.get('trajectory',{}).get('rms_path_m')
            row['localization_rms_xy_m'] = trial.get('localization_metrics',{}).get('rms_xy_m')
            writer.writerow(row)


def crossed_passage(csv_path, goal, passage):
    start,end = goal.get('action_start_simulation_seconds'),goal.get('action_end_simulation_seconds')
    if start is None or end is None: return dict(crossed=False, crossing_y_m=None)
    with Path(csv_path).open(newline='') as stream:
        rows=[r for r in csv.DictReader(stream) if start<=float(r['simulation_seconds'])<=end]
    line=passage['cross_section_x']
    for a,b in zip(rows,rows[1:]):
        ax,bx=float(a['x']),float(b['x'])
        if ax!=bx and min(ax,bx)<=line<=max(ax,bx):
            y=float(a['y'])+(line-ax)/(bx-ax)*(float(b['y'])-float(a['y']))
            if passage['lower_y']<y<passage['upper_y']:
                return dict(crossed=True,crossing_y_m=y,method='Linear interpolation of 10 Hz physical centerline samples, not a swept-clearance proof')
    return dict(crossed=False,crossing_y_m=None)
