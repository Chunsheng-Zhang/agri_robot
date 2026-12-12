#!/usr/bin/env python3
"""Score fixed-category presence and counts; no bbox IoU or safety claims."""
import argparse
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path
from statistics import mean

VLM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VLM))
sys.path.insert(0, str(VLM/'inference'))
from infer_image import CLASSES, POSITIONS, SCHEMA_VERSION, validate_answer
from infer_batch import read_progress, validate_progress, write_json

def read_json(path): return json.loads(path.read_text(encoding='utf-8'))
def ratio(a,b): return a/b if b else None
def avg(xs): return mean(xs) if xs else None

def f1(tp,fp,fn): return ratio(2*tp, 2*tp+fp+fn)

def counts(obj):
    validate_answer(obj)
    return Counter({(x['category'],x['position']):x['count'] for x in obj['obstacles']})

def total_by_class(c):
    return Counter({k:sum(c[k,p] for p in POSITIONS) for k in CLASSES})

def score(rows):
    stat = {k: Counter() for k in CLASSES}
    valid, exact, count_mae, total_count_error, pos_mae = 0,0,[],[],[]
    syntax_valid, schema_valid, completed = 0,0,0
    lat, loads, speeds = [],[],[]
    for row in rows:
        ref = counts(row['reference']); truth = total_by_class(ref)
        ok = row['prediction'] is not None
        syntax_valid += row.get('json_parse_valid', ok)
        schema_valid += row.get('schema_valid', ok)
        completed += row.get('generation_complete', ok)
        pred = counts(row['prediction']) if ok else Counter()
        got = total_by_class(pred)
        # Invalid outputs are treated as no reported categories for end-to-end recall/F1.
        for c in CLASSES:
            stat[c]['support'] += truth[c] > 0
            stat[c]['tp'] += truth[c]>0 and got[c]>0
            stat[c]['fp'] += truth[c]==0 and got[c]>0
            stat[c]['fn'] += truth[c]>0 and got[c]==0
        if ok:
            valid += 1; exact += ref == pred
            count_mae.append(sum(abs(truth[c]-got[c]) for c in CLASSES)/len(CLASSES))
            total_count_error.append(abs(sum(truth.values())-sum(got.values())))
            pos_mae.append(sum(abs(ref[c,p]-pred[c,p]) for c in CLASSES for p in POSITIONS)/24)
        m = row['metrics']; lat.append(m['wall_time_s'])
        if m.get('load_duration_s') is not None: loads.append(m['load_duration_s'])
        if m.get('tokens_per_second') is not None: speeds.append(m['tokens_per_second'])
    per_class = {}
    for c,s in stat.items():
        tp,fp,fn = (s[k] for k in ('tp','fp','fn'))
        per_class[c] = {**s, 'precision':ratio(tp,tp+fp),'recall':ratio(tp,tp+fn),'f1':f1(tp,fp,fn)}
    micro = Counter()
    for s in stat.values(): micro.update(s)
    tp,fp,fn = (micro[k] for k in ('tp','fp','fn'))
    # Exclude classes absent in reference AND prediction; report coverage explicitly.
    defined_f1 = [v['f1'] for v in per_class.values() if v['f1'] is not None]
    sorted_lat = sorted(lat)
    return {'images':len(rows),'valid_outputs':valid,'invalid_outputs':len(rows)-valid,
            'json_syntax_validity':ratio(syntax_valid,len(rows)),
            'schema_validity':ratio(schema_valid,len(rows)),
            'generation_complete_rate':ratio(completed,len(rows)),
            'output_validity':ratio(valid,len(rows)),'exact_match_all':ratio(exact,len(rows)),
            'micro_precision':ratio(tp,tp+fp),'micro_recall':ratio(tp,tp+fn),'micro_f1':f1(tp,fp,fn),
            'macro_f1_defined_classes':avg(defined_f1), 'macro_f1_class_count':len(defined_f1),
            'reference_class_coverage':sum(s['support']>0 for s in stat.values()),'per_class':per_class,
            'count_mae_per_class_valid_only':avg(count_mae),'total_count_mae_valid_only':avg(total_count_error),
            'position_count_mae_per_class_position_valid_only':avg(pos_mae),
            'latency_mean_s':avg(lat),'latency_p95_s_nearest_rank':sorted_lat[math.ceil(.95*len(lat))-1] if lat else None,
            'load_mean_s':avg(loads),'tokens_per_second_mean':avg(speeds)}

def main():
    p=argparse.ArgumentParser(); p.add_argument('--run-name',required=True); p.add_argument('--allow-partial',action='store_true'); args=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_.-]+',args.run_name) or args.run_name in ('.','..'):
        p.error('invalid run name')
    run=VLM/'runs/benchmark'/args.run_name
    metadata=read_json(run/'metadata.json'); samples=read_json(run/'samples.json')
    if metadata['schema_version'] != SCHEMA_VERSION:
        raise ValueError('schema version mismatch')
    rows=read_progress(run/'predictions.jsonl')
    validate_progress(rows,samples)
    if not rows or (len(rows)!=len(samples) and not args.allow_partial):
        raise ValueError(f'incomplete run: {len(rows)}/{len(samples)}; resume inference first')
    subsets = {'real_original_name':[r for r in rows if r['source']=='real' and r['kind']=='original_name'],
               'real_suffixed_name':[r for r in rows if r['source']=='real' and r['kind']=='suffixed_name'],
               'synthesis':[r for r in rows if r['source']=='synthesis']}
    report={'model':metadata['config']['model'],'model_digest':metadata['model_digest'],
            'schema_version':SCHEMA_VERSION,'schema_constrained':metadata['config']['structured'],
            'split':metadata['config']['split'], 'expected_images':len(samples),
            'complete':len(rows)==len(samples),'overall':score(rows),'subsets':{k:score(v) for k,v in subsets.items() if v},
            'notes':['JSON syntax, schema validity, generation completion and usable output are separate metrics.',
                     'Schema-constrained generation is not evidence that a model learned formatting through fine-tuning.',
                     'Micro/macro F1 measure class presence per image, not count/position accuracy or bbox mAP.',
                     'Invalid outputs count as exact-match failures and empty predictions for presence metrics.',
                     'Count MAE uses valid outputs only; interpret alongside validity.',
                     'Metrics measure agreement with existing annotations, not open-world obstacle safety.']}
    text=json.dumps(report,ensure_ascii=False,indent=2)
    write_json(run/'metrics.json',report)
    print(text)

if __name__=='__main__': main()
