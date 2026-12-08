"""Export the delivery's machine-readable status from measured rows."""
import csv
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
rows = list(csv.DictReader((root/'COMPARATIVE_RESULTS.csv').open()))
iilabs = {r['method']:r for r in rows if r['dataset']=='IILABS' and r['scope']=='full'}
boreas = [r for r in rows if r['dataset']=='Boreas']
m1, baseline = iilabs['M1'], iilabs['M8A']
def change(k):
    return (float(m1[k])/float(baseline[k])-1)*100
result = {
    'task': 'M8-SUPPLEMENT-MULTI-DATASET-QUALIFICATION-AND-BASELINES',
    'plan_version': 'V2.3',
    'plan_inherited_sha': '337498fc3460d3b400febbdb4efe59931e75ba6c',
    'experiment_parent_sha': '0ce53131fd0ddd6ba1aa48cde5c760144f79f11f',
    'algorithm_changes': False,
    'three_primary_complete_dataset_goal': 'BLOCKED',
    'primary_full_sequences_qualified': 0,
    'primary_full_sequences_run': 0,
    'historical_Shield1_system_axial': 'FAIL',
    'historical_Shield1_ros1_data_chain': 'PASS',
    'cross_dataset_generalization': 'BLOCKED',
    'qualification': {
        'FusionPortable': 'BLOCKED',
        'Newer_College': 'BLOCKED',
        'Boreas_full': 'BLOCKED',
        'Boreas_short_run': 'PASS' if len(boreas)==2 and all(int(r['severe_events'])==0 for r in boreas) else 'BLOCKED',
        'MulRan_fallback': 'BLOCKED',
        'GEODE_Shield1': 'HISTORICAL_CONDITIONAL',
        'IILABS_Slippage': 'CONDITIONAL_TRACKING_PASS',
    },
    'IILABS': {
        'all_evaluated_scans': int(m1['scans']),
        'reference_pairs': int(m1['reference_pairs']),
        'novel_blind_walkthrough': False,
        'm1_points_change_pct': change('mean_points'),
        'm1_core_time_change_pct': change('core_median_ms'),
        'm1_ATE_change_pct': change('ATE_RMSE_m'),
        'm1_RPE_change_pct': change('RPE_1s_m'),
        'M1_vs_full_frozen_targets': 'PASS_CONDITIONAL',
        'M1_vs_equal_budget_superiority': 'FAIL',
        'random_seeds': [7,19,31],
        'seed': json.loads((root/'IILABS_SEED.json').read_text()),
    },
    'Boreas_assets': json.loads((root/'BOREAS_ASSET_RECEIPT.json').read_text()),
    'Boreas_short': {r['method']: {k: float(r[k]) for k in
        ('scans','reference_pairs','ATE_RMSE_m','position_RPE_1s_m','max_m','severe_events','map_updates','core_median_ms')} for r in boreas},
    'next': 'WAIT_FOR_RESEARCH_ACCEPTANCE',
}
(root/'results.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
