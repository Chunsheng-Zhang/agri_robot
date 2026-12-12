#!/usr/bin/env python3
"""继承YOLO划分进行结构化VLM评估，支持冻结样本、逐条保存和断点续跑。"""
import argparse
import base64
import fcntl
import hashlib
import json
import os
import random
import re
import sys
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from urllib.parse import urlparse

import yaml
import infer_image as single

VLM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VLM))
from infer_image import (CLASSES, POSITIONS, SCHEMA, SCHEMA_VERSION, build_prompt,
                         canonical_answer, inspect_response, parse_answer, validate_answer)
YOLO = VLM.parent / 'datasets/yolo/AgriObstacles'
DATA = VLM.parent / 'datasets/vlm/AgriObstacles'


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write_json(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    tmp.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_yolo():
    single.check_yolo_training()


def api(cfg, endpoint, payload=None):
    config = {'api': {'url': cfg['api_url']+'/api/generate', 'timeout': cfg['timeout']}}
    return single.api_request(config, None if endpoint == '/api/generate' else endpoint, payload)


def label_reference(path):
    pairs = Counter()
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        cid, xc, yc, width, height = line.split()
        cid = int(cid)
        if not 0 <= cid < len(CLASSES):
            raise ValueError(f'标签类别不匹配: {path}')
        xc = float(xc)
        position = 'left' if xc < 1/3 else 'center' if xc < 2/3 else 'right'
        pairs[CLASSES[cid], position] += 1
    return {'obstacles': [{'category': c, 'position': p, 'count': n} for (c,p),n in pairs.items()]}


def load_samples(split):
    names = yaml.safe_load((YOLO/'data.yaml').read_text())['names']
    ordered = names if isinstance(names, list) else [names[i] for i in range(len(names))]
    if ordered != CLASSES:
        raise ValueError('YOLO类别顺序与结构化约定不一致')
    manifest = read_json(YOLO/'split_manifest.json')
    index, owners, hashes = {}, {}, {}
    for row in manifest:
        for key, mapping in [(row['group'], owners), (row['sha256'], hashes)]:
            if mapping.setdefault(key, row['split']) != row['split']:
                raise ValueError('YOLO manifest存在跨集合分组或哈希泄漏')
        if row['split'] == split:
            key = Path(row['output_image']).name
            if key in index:
                raise ValueError('manifest图片名重复: '+key)
            index[key] = row
    samples, seen = [], set()
    for row in read_json(DATA/f'{split}.json'):
        conv = row['conversations']
        if len(conv) != 2 or conv[0]['from'] != 'human' or conv[1]['from'] != 'gpt':
            raise ValueError('问答格式错误')
        question = conv[0]['value']
        if 'JSON' not in question or 'obstacles' not in question:
            continue  # 只选现有数据的结构化任务；不把参考答案传入模型。
        rel = Path(row['image'])
        if rel.is_absolute() or '..' in rel.parts or rel.parts[:2] != ('images',split):
            raise ValueError(f'非法图片相对路径: {rel}')
        key = rel.as_posix()
        if key in seen or rel.name not in index or not (YOLO/rel).is_file():
            raise ValueError(f'重复或缺失图片: {key}')
        seen.add(key)
        source = index[rel.name]
        ref = parse_answer(conv[1]['value'])
        label = YOLO/'labels'/split/(rel.stem+'.txt')
        if canonical_answer(ref) != canonical_answer(label_reference(label)):
            raise ValueError(f'现有VLM答案与YOLO标签不一致: {key}')
        samples.append({'image':key, 'group':source['group'], 'source':source['source'],
                        'kind':source.get('kind','unknown'), 'image_sha256':source['sha256'],
                        'question':question.replace('<image>','',1).strip(), 'reference':ref})
    if not samples or seen != {f'images/{split}/{name}' for name in index}:
        raise ValueError('结构化问答没有完整覆盖已有YOLO集合')
    return samples


def select_samples(samples, limit, seed):
    if limit == 0:
        return sorted(samples, key=lambda x:x['image'])
    rng = random.Random(seed)
    candidates = sorted(samples, key=lambda x:x['image'])
    rng.shuffle(candidates)
    classes = lambda s: {x['category'] for x in s['reference']['obstacles']}
    freq = Counter(c for s in candidates for c in classes(s))
    selected, groups, covered = [], set(), set()
    for c in sorted(freq, key=lambda c:(freq[c],c)):
        if c in covered or len(selected) >= limit:
            continue
        pool = [s for s in candidates if c in classes(s) and s['group'] not in groups]
        if pool:
            s = max(pool, key=lambda s:(len(classes(s)-covered), s['kind']=='original_name'))
            selected.append(s); groups.add(s['group']); covered.update(classes(s))
    for s in sorted(candidates, key=lambda s:s['kind']!='original_name'):
        if len(selected) >= limit:
            break
        if s['group'] not in groups:
            selected.append(s); groups.add(s['group'])
    if len(selected) < limit:
        raise ValueError(f'只有{len(selected)}个独立组，减少limit或使用0评估全量')
    return selected


def infer_one(cfg, sample):
    check_yolo()
    image = YOLO/sample['image']
    if sha(image) != sample['image_sha256']:
        raise ValueError('图片内容变化: '+sample['image'])
    prompt = build_prompt(sample['question'])
    payload = {'model':cfg['model'], 'prompt':prompt,
               'images':[base64.b64encode(image.read_bytes()).decode('ascii')],
               'stream':False, 'keep_alive':cfg['keep_alive'], 'options':cfg['options']}
    if cfg['structured']:
        payload['format'] = SCHEMA
    start = time.perf_counter()
    result = api(cfg, '/api/generate', payload)
    elapsed = time.perf_counter()-start
    raw = result.get('response','')
    checks = inspect_response(raw, result.get('done'), result.get('done_reason'))
    metrics = {k+'_s':result[k]/1e9 for k in ('total_duration','load_duration','prompt_eval_duration','eval_duration')
               if isinstance(result.get(k),(float,int))}
    metrics.update(wall_time_s=elapsed, eval_count=result.get('eval_count'), prompt_eval_count=result.get('prompt_eval_count'))
    duration = metrics.get('eval_duration_s',0)
    metrics['tokens_per_second'] = metrics['eval_count']/duration if duration > 0 and isinstance(metrics['eval_count'],int) else None
    return {**sample, 'prompt':prompt, 'raw_response':raw, **checks,
            'done':result.get('done'), 'done_reason':result.get('done_reason'), 'metrics':metrics}


def read_progress(path, repair=False):
    if not path.exists():
        return []
    lines = path.read_bytes().splitlines(keepends=True)
    rows = []
    for i,line in enumerate(lines):
        try:
            row = json.loads(line)
            if not isinstance(row,dict):
                raise ValueError('进度行不是对象')
            rows.append(row)
        except (ValueError,UnicodeError):
            if repair and i == len(lines)-1 and not line.endswith(b'\n'):
                path.write_bytes(b''.join(lines[:i])); break
            raise
    if repair and rows and not path.read_bytes().endswith(b'\n'):
        with path.open('ab') as stream:
            stream.write(b'\n')
    return rows


def validate_progress(rows, samples):
    expected = {s['image']:s for s in samples}
    seen = set()
    for row in rows:
        image = row['image']
        if image in seen or image not in expected or any(row.get(k)!=v for k,v in expected[image].items()):
            raise ValueError('重复、未知或参考答案变化的进度记录')
        actual = inspect_response(row['raw_response'], row['done'], row['done_reason'])
        if any(row.get(k)!=v for k,v in actual.items()):
            raise ValueError('进度中的原始回答与解析字段不一致')
        seen.add(image)
    return seen


def load_config(path, args):
    cfg = yaml.safe_load(path.read_text())
    for key in ('model','split','limit','run_name','structured'):
        value = getattr(args,key,None)
        if value is not None:
            cfg[key] = value
    if cfg['split'] not in ('val','test') or type(cfg['limit']) is not int or cfg['limit'] < 0:
        raise ValueError('split须为val/test，limit须为非负整数')
    if not re.fullmatch(r'[A-Za-z0-9_.-]+',cfg['run_name']) or cfg['run_name'] in ('.','..'):
        raise ValueError('run_name格式错误')
    parsed = urlparse(cfg['api_url'])
    if parsed.scheme!='http' or parsed.hostname not in ('127.0.0.1','localhost','::1') or parsed.username or parsed.password or parsed.path not in ('','/') or parsed.query or parsed.fragment:
        raise ValueError('仅允许本机Ollama HTTP根地址')
    cfg['api_url'] = cfg['api_url'].rstrip('/')
    if type(cfg['structured']) is not bool or cfg['timeout'] <= 0:
        raise ValueError('structured须为布尔，timeout须为正数')
    if any(type(cfg['options'][k]) is not int or cfg['options'][k]<=0 for k in ('num_ctx','num_predict')):
        raise ValueError('num_ctx、num_predict须为正整数')
    return cfg


def run_evaluation(cfg,samples,metadata,run,resume=False):
    if resume:
        if not run.is_dir():
            raise FileNotFoundError('续跑目录不存在: '+str(run))
    else:
        run.mkdir(parents=True,exist_ok=False)
    with (run/'.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if resume:
            if read_json(run/'metadata.json') != metadata or read_json(run/'samples.json') != samples:
                raise ValueError('续跑配置、模型、代码、样本或数据指纹变化，请创建新run_name')
        else:
            write_json(run/'metadata.json',metadata)
            write_json(run/'samples.json',samples)
        progress = run/'predictions.jsonl'
        rows = read_progress(progress,repair=True)
        seen = validate_progress(rows,samples)
        status, error = 'running', None
        def summary():
            write_json(run/'summary.json',{'status':status, 'expected_images':len(samples),
                'completed_images':len(rows), 'valid_outputs':sum(r['prediction'] is not None for r in rows),
                'error':error, 'updated_at':datetime.now().astimezone().isoformat()})
        summary()
        try:
            with progress.open('a',encoding='utf-8') as stream:
                for sample in samples:
                    if sample['image'] in seen:
                        continue
                    row = infer_one(cfg,sample)
                    stream.write(json.dumps(row,ensure_ascii=False)+'\n'); stream.flush(); os.fsync(stream.fileno())
                    rows.append(row)
                    print(f'{len(rows)}/{len(samples)} valid={row["prediction"] is not None} {sample["image"]}',flush=True)
                    summary()
            status = 'complete'
        except BaseException as exc:
            status = 'interrupted' if isinstance(exc,KeyboardInterrupt) else 'failed'
            error = repr(exc)
            raise
        finally:
            summary()
    print('批量结果:',run,flush=True)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=VLM/'config/evaluation.yaml')
    p.add_argument('--model'); p.add_argument('--split',choices=['val','test'])
    p.add_argument('--limit',type=int); p.add_argument('--run-name')
    p.add_argument('--structured',action=argparse.BooleanOptionalAction,default=None)
    p.add_argument('--resume',action='store_true')
    p.add_argument('--prepare-only',action='store_true',help='仅验证已有数据和预览抽样，不调用模型')
    args = p.parse_args(argv)
    cfg = load_config(args.config,args)
    samples = select_samples(load_samples(cfg['split']),cfg['limit'],cfg['seed'])
    coverage = Counter(x['category'] for s in samples for x in s['reference']['obstacles'])
    print(f'{cfg["split"]}: {len(samples)}张, {len({s["group"] for s in samples})}组, 类别条目{dict(coverage)}',flush=True)
    if args.prepare_only:
        for s in samples[:20]:
            print(s['image'],s['group'],s['kind'])
        return
    check_yolo()
    version = api(cfg,'/api/version')['version']
    if cfg['model'].startswith('qwen3-vl') and tuple(map(int,re.findall(r'\d+',version)[:3])) < (0,12,7):
        raise RuntimeError('Qwen3-VL至少需要Ollama 0.12.7')
    model = next((m for m in api(cfg,'/api/tags')['models'] if cfg['model'] in (m.get('name'),m.get('model'))),None)
    if not model or not model.get('digest'):
        raise RuntimeError('本机未找到模型，不自动下载')
    metadata = {'config':cfg, 'model_digest':model['digest'], 'ollama_version':version,
                'schema_version':SCHEMA_VERSION, 'schema':SCHEMA,
                'inputs_sha256':{str(x.relative_to(VLM.parent)):sha(x) for x in
                    [DATA/f'{cfg["split"]}.json',YOLO/'split_manifest.json',YOLO/'data.yaml']},
                'code_sha256':{str(x.relative_to(VLM)):sha(x) for x in
                    [Path(__file__).resolve(),VLM/'inference/infer_image.py']},
                'prompts':[build_prompt(s['question']) for s in samples]}
    run = VLM/'runs/benchmark'/cfg['run_name']
    run_evaluation(cfg,samples,metadata,run,args.resume)


if __name__ == '__main__':
    main()
