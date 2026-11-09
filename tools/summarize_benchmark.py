#!/usr/bin/env python3
"""Recompute a benchmark summary without rerunning or overwriting trials."""
import argparse
import json
from pathlib import Path
from prm_sentry_evaluation.reporting import summarize


def main():
    parser = argparse.ArgumentParser(description=__doc__); parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    trials = [json.loads(p.read_text()) for p in sorted(args.directory.glob('trial_*/trial.json'))]
    report = summarize(trials)
    original = args.directory/'report.json'
    if original.is_file():
        saved = json.loads(original.read_text())
        report.update({key:saved.get(key) for key in ('error','planned_trials')})
    report['completed_trials'] = len(trials)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__': main()
