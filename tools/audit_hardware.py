#!/usr/bin/env python3
"""Read-only CAD inventory and archive provenance. Never extracts, converts or edits CAD."""
import argparse
from collections import Counter
import datetime
import hashlib
import json
from pathlib import Path
import re
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad-root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(); root = args.cad_root.resolve()
    files = [p for folder in ('Chassis','Gimbal','manufacturing','interference check')
             for p in (root/folder).rglob('*') if p.is_file() and not p.name.startswith('~$')]
    files += [p for p in (root/'Sentry Assem.SLDASM', root/'Sentry(HasErrors).zip') if p.is_file()]
    report = dict(schema_version=1, current_design_confirmed_by_user=True, files=len(files),
                  extension_counts=dict(Counter(p.suffix.lower() for p in files)),
                  native_assembly_read=False, warning='STEP metadata/part files are not assembled robot dimensions or verified mass properties')
    archive = root/'Sentry(HasErrors).zip'
    if archive.is_file():
        with zipfile.ZipFile(archive) as z:
            report['archive'] = dict(sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                                     member_files=sum(not i.is_dir() for i in z.infolist()), crc_integrity=z.testzip() or 'PASS')
    steps = []
    for path in files:
        if path.suffix.lower() not in ('.step','.stp'): continue
        data = path.read_text(encoding='latin1')
        steps.append(dict(file=str(path.relative_to(root)), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                          units=sorted(set(re.findall(r'SI_UNIT\s*\([^)]*\)',data))),
                          assembly_occurrences=len(re.findall(r'NEXT_ASSEMBLY_USAGE_OCCURRENCE\s*\(',data))))
    report['step_files'] = steps
    output = args.output or Path('results')/('hardware_audit_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.json')
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('x') as stream: json.dump(report,stream,indent=2); stream.write('\n')
    print(json.dumps({k:v for k,v in report.items() if k!='step_files'},indent=2)); print('Saved:',output)


if __name__ == '__main__': raise SystemExit(main())
