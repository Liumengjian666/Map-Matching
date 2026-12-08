"""Check delivered metric schema and common output/point-budget invariants."""
import csv
from pathlib import Path
import sys

root = Path(sys.argv[1])
def read(name):
    with (root/name).open() as f:
        return list(csv.DictReader(f))
manifest = read('DATASET_MANIFEST.csv')
gates = read('BASELINE_QUALIFICATION.csv')
rows = read('COMPARATIVE_RESULTS.csv')
assert {r['dataset'] for r in manifest} >= {'FusionPortable','Newer College','Boreas'}
assert all(None not in r and all(v is not None for v in r.values()) for r in manifest+gates+rows)
for r in rows:
    name = f"{r['scope']}_{r['method']}_trajectory.csv"
    if r['dataset']=='Boreas':
        name = 'Boreas_'+name
    trace = read(name)
    assert len(trace)==int(r['scans'])
    assert sum(int(x['map_updates']) for x in trace)==int(r['map_updates'])
    assert max(float(x['APE_m']) for x in trace)==float(r['max_m'])
    assert int(r['reference_pairs']) == len(trace)
by_arm = {r['method']:r for r in rows if r['dataset']=='IILABS' and r['scope']=='full'}
assert len(by_arm)==9
sampling = [by_arm[m]['mean_points'] for m in ('M1','Random7','Random19','Random31')]
assert len(set(sampling))==1
assert (root/'full_A_trajectory.csv').read_bytes()==(root/'full_M8A_trajectory.csv').read_bytes()
print(f'{len(manifest)} data rows, {len(gates)} gates, {len(rows)} metric rows verified')
