"""Collect only complete measured arms, while preserving partial acquisition status."""
import csv
import hashlib
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[2]
reports=root/'docs/m8_full'
boreas,fp=map(Path,sys.argv[1:])
prior=root/'docs/m8_supplement/COMPARATIVE_RESULTS.csv'

def csv_read(p):
    with p.open() as f:
        return list(csv.DictReader(f))

def receipt(lab):
    return [json.loads(p.read_text()) for p in sorted((lab/'metrics').glob('*_metrics.json'))]

extra=receipt(boreas)+receipt(fp)
old=[]
iilabs_map=Path('/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd')
for r in csv_read(prior):
    if r['dataset']!='IILABS' or r['scope']!='full':
        continue
    r.update(metric_scope='inherited_OptiTrack_conditioned_initialization',map_bytes=iilabs_map.stat().st_size,
             reference_coverage=1.0,source_wait_s=0)
    old.append(r)
rows=extra+old
base=[r for r in rows if r['method'] in ('A','GICP')]
runtimes=('dataset','method','metric_scope','scans','mean_points','core_median_ms',
          'core_P95_ms','e2e_median_ms','e2e_P95_ms','e2e_max_ms','offline_hz',
          'peak_RSS_KiB','map_bytes','source_wait_s','selection_median_ms')

def write(name,data,fields=None):
    if fields is None:
        fields=list(dict.fromkeys(k for r in data for k in r))
    with (reports/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n',extrasaction='ignore')
        w.writeheader()
        w.writerows(data)

write('FULL_BASELINE_RESULTS.csv',base)
write('COMPARATIVE_RESULTS.csv',rows)
write('RUNTIME_RESULTS.csv',rows,runtimes)
fields=('dataset','sequence','source','acquisition','qualification')
def status(dataset):
    have={r['method'] for r in extra if r['dataset']==dataset}
    return 'COMPLETE_CONDITIONAL' if {'A','GICP'}<=have else 'IN_PROGRESS'
manifest=[
    dict(dataset='Boreas',sequence='2020-12-18 map; 2021-04-08 query',source='Boreas official S3',acquisition='961 winter files (4845161184 B); 8866 query files (44780893392 B)',qualification=status('Boreas')),
    dict(dataset='FusionPortable',sequence='20220216_corridor_day',source='v1 official ROS1 bag and independent Leica map',acquisition='32244197311 B complete archive and Ouster raw inertial stream',qualification=status('FusionPortable')),
    dict(dataset='Newer College',sequence='01_short_experiment',source='official original stereo scans and Leica TLS',acquisition='8001 local of 15301 known scan times; 7300 missing from zip parts 001–005 (10732000530 B)',qualification='BLOCKED'),
    dict(dataset='IILABS',sequence='Slippage',source='independent public Nav A DIFF map and OptiTrack',acquisition='R1 archived 910/910 paired scans, previously exposed',qualification='INHERITED_CONDITIONAL'),
    dict(dataset='GEODE',sequence='Shield1',source='archived M7',acquisition='same-recording disjoint go-and-return',qualification='HISTORICAL_ONLY'),
]
write('DATASET_MANIFEST.csv',manifest,fields)
def completed_assets():
    with (boreas/'objects.tsv').open() as f:
        rows=list(csv.reader(f,delimiter='\t'))
    result={}
    for seq in sorted({r[0] for r in rows}):
        part=[r for r in rows if r[0]==seq]
        good=[r for r in part if (boreas/seq/(r[1]+'.bin')).is_file()
              and (boreas/seq/(r[1]+'.bin')).stat().st_size==int(r[3])]
        result[seq]=dict(required=len(part),sizes_verified=len(good),expected_bytes=sum(int(r[3]) for r in part),
                         cached_verified_bytes=sum(int(r[3]) for r in good))
    return result

m7={r['arm']:r for r in csv_read(root/'docs/m7_lean/CONTINUOUS_LOCALIZATION_RESULTS.csv')}
errata={k:{'rpe1_ax_rmse_m':float(m7[k]['rpe1_ax_rmse_m']) if m7[k]['rpe1_ax_rmse_m'] else None,'rpe10_ax_rmse_m':float(m7[k]['rpe10_ax_rmse_m'])} for k in ('A','B','F','J')}
counts=sum({'A','GICP'}<={r['method'] for r in extra if r['dataset']==lab} for lab in ('Boreas','FusionPortable'))
results=dict(task='M8-SUPPLEMENT-R2-FULL-BASELINES-AND-DATA-CLOSURE',
             plan='34e68d376402e5e4fbd225e6f6bcd9c3a544a965',
             inherited_experiment='c92e14768e3c549761f5aec38f857a7963687d7e',
             full_complete_new_datasets=counts,full_complete_conditional_including_iilabs=counts+1,
             primary_original_three_complete='BLOCKED',
             datasets=manifest, Boreas_assets=completed_assets(),
             Boreas_manifest_sha256=hashlib.sha256((boreas/'objects.tsv').read_bytes()).hexdigest(),
             verified_full_metrics=extra, shield1_errata=errata)
(reports/'results.json').write_text(json.dumps(results,indent=2)+'\n')
