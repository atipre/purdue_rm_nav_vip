#!/usr/bin/env python3
"""Validate neutral-CAD preparation without importing/replacing the runtime robot."""
import argparse
import json
from pathlib import Path
import yaml
from prm_sentry_description.hardware_import import validate_import


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--cad-root', type=Path, default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    report = validate_import(yaml.safe_load(args.manifest.read_text()), args.cad_root)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['ready_for_hardware_profile'] else 2


if __name__ == '__main__': raise SystemExit(main())
