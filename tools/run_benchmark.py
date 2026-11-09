#!/usr/bin/env python3
"""Review experiments by default; --run authorizes isolated simulated motion.

First runs the existing deliberate-contact positive control in a fresh training
world, then a fresh maze launch per trial. Does not contact hardware or kill
unrelated processes. Live checks are not replaced with static/dry-run results.
"""
import argparse
import datetime
import hashlib
import itertools
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import uuid

from ament_index_python.packages import get_package_share_directory
from prm_sentry_description.model import load_profile, render_model
from prm_sentry_bringup.footprint import collision_footprint
from prm_sentry_bringup.maze_map import collision_boxes
from prm_sentry_evaluation.scenarios import load_scenarios, geometry_check
from prm_sentry_evaluation.reporting import expectation, summarize, trajectory_window, localization_window, save_json, write_trial_csv, crossed_passage
from prm_sentry_evaluation.processes import OwnedProcess

ROOT = Path(__file__).resolve().parents[1]


def provenance(profile, scenario_file):
    def git(*args): return subprocess.check_output(['git', *args], cwd=ROOT, text=True).strip()
    files = sorted([*ROOT.joinpath('src').rglob('*.py'), *ROOT.joinpath('src').rglob('*.cpp'),
                    *ROOT.joinpath('src').rglob('*.hpp'), *ROOT.joinpath('src').rglob('*.yaml'),
                    *ROOT.joinpath('src').rglob('*.xml'), *ROOT.joinpath('tools').glob('*.py')])
    files += [profile, scenario_file, ROOT/'src/prm_sentry_sim/worlds/turtlebot4_maze.sdf']
    versions = subprocess.run(['dpkg-query', '-W', 'ros-humble-nav2-controller', 'ros-humble-nav2-mppi-controller',
                               'ros-humble-nav2-amcl', 'libignition-gazebo6'], capture_output=True, text=True)
    return dict(commit=git('rev-parse', 'HEAD'), dirty=bool(git('status', '--porcelain')),
                file_sha256={str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                             for p in set(files)}, system=platform.platform(), python=sys.version,
                package_versions=versions.stdout, dri_available=Path('/dev/dri').exists(),
                warning='Stress seed controls injection draws, not all Gazebo/AMCL/MPPI nondeterminism; geometry/dynamics provisional')


def require_empty_domain(env):
    result = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], env=env, cwd=ROOT, capture_output=True, text=True, timeout=10)
    nodes = [line for line in result.stdout.splitlines() if line.startswith('/')]
    if result.returncode or nodes or 'Operation not permitted' in result.stderr:
        raise RuntimeError('Isolated ROS domain unavailable or already occupied: '+str(nodes)+' '+result.stderr[-500:])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true', help='Authorize simulator launches and goals; otherwise dry-run only')
    parser.add_argument('--positive-control-only', action='store_true')
    parser.add_argument('--controllers', nargs='+', choices=['dwb', 'dwb_matched', 'mppi'], default=['dwb_matched', 'mppi'])
    parser.add_argument('--stresses', nargs='+', choices=['nominal', 'scan_noise', 'scan_dropout', 'odom_bias'], default=['nominal'])
    parser.add_argument('--scenarios', nargs='+')
    parser.add_argument('--scenario-file', type=Path)
    parser.add_argument('--profile', type=Path)
    parser.add_argument('--localization', choices=['amcl', 'ground_truth'], default='amcl')
    parser.add_argument('--repetitions', type=int, default=3)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--domain-id', type=int, default=43)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.repetitions <= 100 or not 0 <= args.seed < 2**31-100 or not 1 <= args.domain_id <= 100:
        parser.error('repetitions 1..100, seed 0..2^31-101, isolated domain 1..100 required')
    profile = (args.profile or Path(get_package_share_directory('prm_sentry_description'))/'config/provisional_omni.yaml').resolve()
    scenario_file = (args.scenario_file or Path(get_package_share_directory('prm_sentry_evaluation'))/'config/scenarios.yaml').resolve()
    scenarios = load_scenarios(scenario_file)
    if args.scenarios:
        if set(args.scenarios)-{s['id'] for s in scenarios}: parser.error('Unknown scenario ID')
        scenarios = [s for s in scenarios if s['id'] in args.scenarios]
    if args.localization == 'ground_truth': scenarios = [s for s in scenarios if s['id'] != 'offset_initialization']
    p = load_profile(profile)
    if p['profile'] != 'provisional_omni': parser.error('Benchmark currently requires the reviewed provisional omni profile')
    sdf, _ = render_model(p); footprint = collision_footprint(sdf)
    boxes = collision_boxes(ROOT/'src/prm_sentry_sim/worlds/turtlebot4_maze.sdf')
    checks = {s['id']: geometry_check(s, boxes, footprint) for s in scenarios}
    jobs = [dict(controller=c, stress=stress, scenario=s['id'], specification=s, repetition=r,
                 seed=args.seed+r, localization=args.localization)
            for r, s, stress, c in itertools.product(range(args.repetitions), scenarios, args.stresses, args.controllers)]
    if args.positive_control_only: jobs = []
    print(json.dumps(dict(dry_run=not args.run, positive_control_first=True, trial_count=len(jobs),
                          geometry_checks=checks, jobs=[{k:v for k,v in j.items() if k!='specification'} for j in jobs]), indent=2))
    if not args.run:
        print('DRY RUN ONLY: no processes, motion, sensor validation or achieved benchmark results.')
        return 0
    interrupted = [False]
    signal.signal(signal.SIGINT, lambda *_: interrupted.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: interrupted.__setitem__(0, True))
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    output = (args.output or ROOT/'results'/('benchmark_'+stamp)).resolve()
    output.mkdir(parents=True, exist_ok=False)
    manifest = dict(schema_version=1, created_utc=stamp, provenance=provenance(profile, scenario_file),
                    options=vars(args) | {'profile': str(profile), 'scenario_file': str(scenario_file), 'output': str(output)},
                    geometry_checks=checks, jobs=jobs)
    manifest['options'] = {k:str(v) if isinstance(v, Path) else v for k,v in manifest['options'].items()}
    save_json(output/'manifest.json', manifest)
    trials = []; overall_error = None
    env = os.environ.copy(); env['ROS_DOMAIN_ID'] = str(args.domain_id)
    env['ROS2CLI_NO_DAEMON'] = '1'

    def command(command, folder, name, seconds, launch):
        child = OwnedProcess(command, folder/(name+'.log'), env, ROOT)
        try: return child.wait(seconds, interrupted=lambda: interrupted[0], dependency=launch)
        finally: child.close()

    def start_launch(command_line, folder):
        env['ROS_LOG_DIR'] = str(folder/'ros_logs')
        require_empty_domain(env)
        env['IGN_PARTITION'] = 'prm_eval_'+uuid.uuid4().hex
        return OwnedProcess(command_line, folder/'launch.log', env, ROOT)

    try:
        positive = output/'positive_control'; positive.mkdir()
        launch = None
        try:
            print('Running isolated physical-contact positive control...', flush=True)
            launch = start_launch(['ros2','launch','prm_sentry_sim','sim.launch.py', 'world:=training',
                'command_source:=manual', f'headless:={str(not args.gui).lower()}', f'results_dir:={positive}'], positive)
            code = command([sys.executable, str(ROOT/'tools/check_collisions.py'), '--drive', '--output', str(positive/'check.json')], positive, 'check', 90, launch)
            if code != 0: raise RuntimeError('Positive-control test failed; inspect positive_control/check.log')
        finally:
            if launch is not None: save_json(positive/'shutdown.json', launch.close())
        summaries = list(positive.glob('collisions_*.json'))
        native = json.loads(summaries[0].read_text()) if len(summaries) == 1 else {}
        verified = native.get('measurement_ready') is True and type(native.get('collisions')) is int and native['collisions'] >= 1
        if not verified: raise RuntimeError('Positive-control native summary absent/unverified; do not benchmark collision-free claims')
        save_json(output/'positive_control.json', dict(verified=True, summary=str(summaries[0].relative_to(output))))
        for index, job in enumerate(jobs):
            if interrupted[0]: raise RuntimeError('Experiment interrupted')
            folder = output/f"trial_{index:04d}_{job['scenario']}_{job['controller']}_{job['stress']}"; folder.mkdir()
            trial = {k:v for k,v in job.items() if k!='specification'}; trial['directory'] = folder.name
            spec = job['specification']; launch = None
            print(f"Trial {index+1}/{len(jobs)}: {trial}", flush=True)
            try:
                launch = start_launch(['ros2','launch','prm_sentry_evaluation','evaluate.launch.py',
                    f"localization:={job['localization']}", f"controller:={job['controller']}", f"stress:={job['stress']}",
                    f"stress_seed:={job['seed']}", f'profile:={profile}', f'results_dir:={folder}',
                    f'headless:={str(not args.gui).lower()}', 'rviz:=false'], folder)
                if job['localization'] == 'amcl':
                    x,y,yaw = spec['initial_guess']
                    code = command([sys.executable,str(ROOT/'tools/set_initial_pose.py'),'--x',str(x),'--y',str(y),'--yaw',str(yaw),
                                    '--timeout','45'], folder, 'seed', 50, launch)
                    if code: raise RuntimeError('Initial pose submission failed; inspect seed.log')
                preflight = [sys.executable,str(ROOT/'tools/nav_preflight.py'),'--localization',job['localization'],
                             '--timeout','45','--output',str(folder/'preflight.json')]
                if command(preflight, folder, 'preflight', 50, launch): raise RuntimeError('Readiness failed; inspect preflight.json/log')
                facts = json.loads((folder/'preflight.json').read_text())['facts']
                expected_plugin = 'nav2_mppi_controller::MPPIController' if job['controller']=='mppi' else 'dwb_core::DWBLocalPlanner'
                expected_scan = '/sim/scan_nav' if job['stress'] in ('scan_noise','scan_dropout') else '/sim/scan'
                if facts['controller_plugin'] != expected_plugin or facts['scan_topic'] != expected_scan:
                    raise RuntimeError('Active controller/scan pipeline differs from requested experiment')
                x,y,yaw = spec['goal']
                goal = [sys.executable,str(ROOT/'tools/nav_goal.py'),'--x',str(x),'--y',str(y),'--yaw',str(yaw),
                        '--localization',job['localization'],'--timeout',str(spec['timeout']),
                        '--require-collision-monitor','--output',str(folder/'goal.json')]
                if spec['kind'] == 'cancel': goal += ['--cancel-after', str(spec['cancel_after'])]
                trial['goal_command_exit_code'] = command(goal, folder, 'goal', spec['timeout']+90, launch)
                if not (folder/'goal.json').exists(): raise RuntimeError('Goal command produced no result record')
                trial['goal'] = json.loads((folder/'goal.json').read_text())
                trial['expectation'] = expectation(spec['kind'], trial['goal'])
            except Exception as error:
                trial['error'] = str(error); trial['expectation'] = 'setup_failure' if 'goal' not in trial else 'not_observed'
            finally:
                if launch is not None: trial['shutdown'] = launch.close()
                try:
                    if 'goal' in trial:
                        traces = list(folder.glob('trajectory_*.csv'))
                        if len(traces) == 1:
                            trial['trajectory'] = trajectory_window(traces[0], trial['goal'])
                            if 'passage' in spec: trial['passage'] = crossed_passage(traces[0], trial['goal'], spec['passage'])
                        localization = list(folder.glob('localization_*.csv'))
                        if len(localization) == 1: trial['localization_metrics'] = localization_window(localization[0], trial['goal'])
                except (ValueError, KeyError, OSError) as error:
                    trial['metric_error'] = str(error)
                result = trial.get('goal', {})
                metrics_complete = spec['kind'] != 'navigate' or (trial.get('trajectory',{}).get('path_samples',0) > 0 and
                                    (job['localization'] != 'amcl' or trial.get('localization_metrics',{}).get('samples',0) > 0))
                trial['diagnostic_pass'] = trial['expectation'] == 'observed' and result.get('collision_free') is True and \
                    (result.get('stop_confirmed') is True or result.get('status') == 'rejected') and metrics_complete and \
                    ('passage' not in spec or trial.get('passage',{}).get('crossed') is True) and \
                    not trial.get('shutdown', {}).get('forced', True) and not trial.get('shutdown', {}).get('group_remaining', True) and 'metric_error' not in trial
                save_json(folder/'trial.json', trial); trials.append(trial)
            if trial['expectation'] == 'setup_failure': raise RuntimeError('Stopped after setup failure; fix evidence before further trials')
    except Exception as error:
        overall_error = str(error); print('BENCHMARK INCOMPLETE:', overall_error, flush=True)
    finally:
        report = summarize(trials); report.update(error=overall_error, completed_trials=len(trials), planned_trials=len(jobs))
        save_json(output/'report.json', report)
        write_trial_csv(output/'trials.csv', trials)
        print('Saved experiment:', output, flush=True)
    return 1 if overall_error or any(not t.get('diagnostic_pass') for t in trials) else 0


if __name__ == '__main__': raise SystemExit(main())
