"""Rebuild numerical evidence and the static lab's scenario data."""
import argparse
import csv
from dataclasses import asdict
from importlib.metadata import PackageNotFoundError, version
import gzip
import json
from pathlib import Path
from shutil import copy2
import subprocess

import yaml

from .model import Parameters, simulate

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT.parents[1] / 'apps/control-lab/dist/assets/vehicle'


def configs(path=ROOT / 'configs/scenarios.yaml'):
    data = yaml.safe_load(path.read_text())
    for name, overrides in data['scenarios'].items():
        config = dict(data['defaults'], **overrides, id=name)
        config['parameters'] = asdict(Parameters(**config['parameters']))
        yield config


def dump(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, allow_nan=False, separators=(',', ':')) + '\n')


def dependency_versions():
    dependencies = {}
    for key in ('numpy', 'matplotlib', 'PyYAML', 'Pillow', 'control', 'pytest'):
        try:
            dependencies[key] = version(key)
        except PackageNotFoundError:
            dependencies[key] = None
    return dependencies


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['run-all', 'animate'])
    args = parser.parse_args()
    scenarios = list(configs())
    runs = {c['id']: [dict(row) for row in simulate(c)] for c in scenarios}
    from .visuals import plots, animations
    if args.command == 'animate':
        animations(scenarios, runs, ROOT / 'results')
        target = APP / 'animations'
        target.mkdir(parents=True, exist_ok=True)
        for asset in (ROOT / 'results/animations').glob('*.gif'):
            copy2(asset, target / asset.name)
        return
    revision = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    for c in scenarios:
        name = c['id']
        rows = runs[name]
        path = ROOT / 'results' / name
        path.mkdir(parents=True, exist_ok=True)
        with (path / 'timeseries.csv').open('w', newline='') as file:
            writer = csv.DictWriter(file, rows[0], lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
        last = rows[-1]
        summary = dict(final_speed_mps=last['v_mps'], final_error_mps=last['error_mps'],
                       peak_wheel_power_W=max(r['power_W'] for r in rows),
                       max_request_N=max(r['u_cmd_N'] for r in rows),
                       max_delivered_N=max(r['u_actual_N'] for r in rows),
                       distance_m=last['x_m'] - rows[0]['x_m'],
                       saturated_fraction=sum(r['saturation'] != 'none' for r in rows[:-1]) / (len(rows)-1),
                       max_balance_residual_N=max(abs(c['parameters']['mass']*r['a_raw_mps2'] -
                           (r['u_actual_N'] - r['resistance_N'])) for r in rows))
        dump(path/'metadata.json', dict(schema_version=1, config=c, sample_count=len(rows), solver='forward_euler',
             dt_s=c['dt_s'], limits_enabled=c['limits_enabled'], event_times_s=[v[0] for v in c['grade_schedule'][1:]],
             units='SI except grade_deg, which is degrees', reference_informational=c['mode']=='open_loop',
             git_base_revision=revision,
             dependencies=dependency_versions(),
             summary=summary, artifacts=['timeseries.csv','overview.png','overview.svg']))
        print(name, summary)
    dump(APP/'scenarios.json', scenarios)
    custom = [dict(scenarios[7], id='mass-limits', parameters=dict(scenarios[7]['parameters'], mass=1900, power_limit=60000, force_limit=5000)),
              dict(scenarios[0], id='zero-negative', initial_state=[0,0], constant_force_N=-50, limits_enabled=True)]
    fixture = [{'config': c, 'rows': runs.get(c['id']) or [dict(r) for r in simulate(c)]}
               for c in scenarios + custom]
    data = json.dumps(fixture, allow_nan=False, separators=(',', ':')).encode()
    fixture_path = APP.parents[2] / 'scripts/vehicle-parity.json.gz'
    fixture_path.write_bytes(gzip.compress(data, mtime=0))
    plots(scenarios, runs, ROOT/'results')
    for name in ('feedforward_comparison.png', 'power_comparison.png'):
        copy2(ROOT / 'results' / name, APP / name)
    copy2(ROOT / 'results/E03/overview.png', APP / 'grade_step.png')


if __name__ == '__main__':
    main()
