"""Bounded, honest SSS experiments; Python orchestrates the C++ executable only."""
import argparse
import collections
import hashlib
import json
import platform
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--executable', type=Path, default=ROOT/'build/local-msvc/Release/paper_sss.exe')
parser.add_argument('--input-dir', type=Path, default=ROOT.parent/'6DOF_Robot-main/Input')
parser.add_argument('--output-dir', type=Path, default=ROOT/'logs/reproducibility')
parser.add_argument('--seconds-per-case', type=float, default=2)
parser.add_argument('--long-e4', type=float, default=0)
parser.add_argument('--only-demos', action='store_true')
args = parser.parse_args()
if args.seconds_per_case <= 0 or args.long_e4 < 0:
    parser.error('experiment time budgets must be positive (long-e4 may be zero)')
args.output_dir.mkdir(parents=True, exist_ok=True)
records = []

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def run(path, seconds, name, expected_path=False):
    destination = args.output_dir/(name+'.json')
    command = [str(args.executable), '--plan', str(path), '--max-seconds', str(seconds), '--output', str(destination)]
    record = dict(input=str(path), input_sha256=sha(path), command=command)
    began = time.monotonic()
    try:
        result = subprocess.run(command, capture_output=True, timeout=seconds+120)
        record['returncode'] = result.returncode
        if not destination.exists():
            raise RuntimeError(result.stderr.decode('utf-8', errors='replace'))
        report = json.loads(destination.read_text(encoding='utf-8-sig'))
        for key in ['status', 'total_nodes', 'expansions', 'seconds', 'path_certificate_valid', 'heuristic']:
            record[key] = report[key]
        if expected_path and (report['status'] != 'PATH' or not report['path_certificate_valid']):
            record['regression_failure'] = 'demo must yield a certified PATH'
        sources = report.get('scene_input_and_sources', {}).get('sources', [])
        record['source_sha256'] = {source['path']: sha(Path(source['path'])) for source in sources}
    except Exception as error:
        record['experiment_error'] = str(error)
        record['status'] = 'EXPERIMENT_ERROR_NO_PATH_CONCLUSION'
    record['wall_seconds_including_input_and_output'] = time.monotonic()-began
    records.append(record)
    (args.output_dir/'summary.json').write_text(json.dumps(records, ensure_ascii=False, indent=2), encoding='utf-8')

for name in ['demo_empty', 'demo_detour']:
    run(ROOT/'data'/(name+'.json'), 15, name, expected_path=True)
if not args.only_demos:
    for path in sorted(args.input_dir.glob('*.json')):
        run(path, args.seconds_per_case, path.stem)
    if args.long_e4:
        run(args.input_dir/'E4r0.2.json', args.long_e4, 'E4r0.2_long')
manifest = dict(platform=platform.platform(), executable=str(args.executable), executable_sha256=sha(args.executable))
manifest['source_sha256'] = {str(p.relative_to(ROOT)): sha(p) for folder in ['src', 'include'] for p in sorted((ROOT/folder).rglob('*')) if p.is_file()}
(args.output_dir/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(dict(cases=len(records), statuses=dict(collections.Counter(r['status'] for r in records))), ensure_ascii=False, indent=2))
raise SystemExit(int(any('experiment_error' in r or 'regression_failure' in r for r in records)))
