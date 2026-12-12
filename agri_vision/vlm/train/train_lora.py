#!/usr/bin/env python3
"""单卡 Qwen3-VL BF16 LoRA：既有结构化数据、仅回答损失、离线加载。"""
import argparse
import csv
import errno
import fcntl
import hashlib
import json
import math
import os
import random
import re
import shutil
import sys
import tempfile
import time
import urllib.error
import urllib.request
from collections import Counter
from datetime import datetime
from pathlib import Path

VLM = Path(__file__).resolve().parents[1]
ROOT = VLM.parent
sys.path.insert(0, str(VLM / 'inference'))
from infer_image import CLASSES, SCHEMA, canonical_answer, parse_answer, check_yolo_training
from infer_batch import label_reference
from training_report import generate_training_report


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write_json(path, obj):
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    tmp.replace(path)


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def load_config(path, profile, max_steps=None):
    import yaml
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
    cfg.update(cfg.pop('profiles')[profile])
    cfg['profile'] = profile
    if max_steps is not None:
        cfg['max_steps'] = max_steps
    for key in ('model', 'data', 'image_root', 'output'):
        cfg[key] = str((ROOT / cfg[key]).resolve())
    for key in ('rank', 'alpha', 'min_pixels', 'max_pixels', 'max_tokens', 'epochs', 'accumulation', 'save_steps'):
        if type(cfg[key]) is not int or cfg[key] <= 0:
            raise ValueError(f'{key} 必须为正整数')
    for key in ('train_limit', 'val_limit', 'max_steps', 'seed'):
        if type(cfg[key]) is not int or cfg[key] < 0:
            raise ValueError(f'{key} 必须为非负整数')
    cfg.setdefault('quick_val_steps', [])
    steps = cfg['quick_val_steps']
    if not isinstance(steps, list) or any(type(step) is not int or step <= 0 for step in steps):
        raise ValueError('quick_val_steps 必须是由正整数构成的列表')
    if steps != sorted(set(steps)):
        raise ValueError('quick_val_steps 必须按升序排列且不能重复')
    if steps:
        for key in ('quick_val_limit', 'quick_val_candidates'):
            if type(cfg.get(key)) is not int or cfg[key] <= 0:
                raise ValueError(f'{key} 必须为正整数')
    if type(cfg['batch_size']) is not int or cfg['batch_size'] != 1:
        raise ValueError('当前只支持 batch_size: 1，通过 accumulation 调整有效批量')
    if cfg['dtype'] != 'bfloat16' or cfg['attention'] not in ('sdpa', 'eager'):
        raise ValueError('当前支持 bfloat16 和 sdpa/eager，不自动量化或安装依赖')
    if type(cfg['gradient_checkpointing']) is not bool:
        raise ValueError('gradient_checkpointing 必须为布尔值')
    for key in ('learning_rate', 'max_grad_norm'):
        if not isinstance(cfg[key], (int, float)) or not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} 必须为有限正数')
    for key in ('dropout', 'warmup_ratio', 'weight_decay'):
        if not isinstance(cfg[key], (int, float)) or not math.isfinite(cfg[key]) or not 0 <= cfg[key] < 1:
            raise ValueError(f'{key} 必须在 [0,1)')
    if cfg['min_pixels'] < 1024 or cfg['min_pixels'] > cfg['max_pixels']:
        raise ValueError('图像像素上下限不合法')
    return cfg


def load_data(data, images):
    """全量核对 train/val 与 YOLO；只读 manifest 的 test 归属，不加载 test 问答。"""
    import yaml
    names = yaml.safe_load((images / 'data.yaml').read_text())['names']
    ordered = names if isinstance(names, list) else [names[i] for i in range(len(names))]
    if ordered != CLASSES or read_json(data / 'schema.json') != SCHEMA:
        raise ValueError('YOLO 类别顺序或结构化协议不一致')
    info = read_json(data / 'dataset_info.json')
    if Path(info['image_base_path']).resolve() != images.resolve():
        raise ValueError('image_root 与 dataset_info.json 的 image_base_path 不一致')
    owner_group, owner_hash, index = {}, {}, {}
    for m in read_json(images / 'split_manifest.json'):
        split = m['split']
        for field, owner in [('group', owner_group), ('sha256', owner_hash)]:
            key = m[field]
            if not key or owner.setdefault(key, split) != split:
                raise ValueError('分组或哈希跨集合泄漏: ' + field)
        key = (split, Path(m['output_image']).name)
        if key in index:
            raise ValueError('manifest 图片重复: ' + str(key))
        index[key] = m
    result = {}
    for split in ('train', 'val'):
        seen, samples = set(), []
        for row in read_json(data / f'{split}.json'):
            rel = Path(row['image'])
            if rel.is_absolute() or '..' in rel.parts or rel.parts[:2] != ('images', split):
                raise ValueError('非法图片路径: ' + str(rel))
            key = rel.as_posix()
            source = index.get((split, rel.name))
            if key in seen or source is None or not (images / rel).is_file():
                raise ValueError('图片重复、缺失或不属于当前集合: ' + key)
            if not (images / rel).resolve().is_relative_to(images.resolve()):
                raise ValueError('图片链接指向 image_root 之外: ' + key)
            conv = row['conversations']
            if (len(conv) != 2 or conv[0]['from'] != 'human' or conv[1]['from'] != 'gpt'
                    or conv[0]['value'].count('<image>') != 1):
                raise ValueError('需要单图、单轮 human/gpt 问答: ' + key)
            question = conv[0]['value'].replace('<image>', '', 1).strip()
            if 'JSON' not in question or 'obstacles' not in question:
                raise ValueError('仅允许结构化任务: ' + key)
            answer = canonical_answer(parse_answer(conv[1]['value']))
            expected = label_reference(images / 'labels' / split / (rel.stem + '.txt'))
            if answer != canonical_answer(expected):
                raise ValueError('结构化答案与 YOLO 标签不一致: ' + key)
            seen.add(key)
            samples.append({'image': key, 'group': source['group'], 'source': source['source'],
                            'sha256': source['sha256'], 'question': question, 'answer': answer})
        if not samples or seen != {f'images/{split}/{name}' for s, name in index if s == split}:
            raise ValueError('结构化数据未完整覆盖 YOLO ' + split)
        result[split] = samples
    return result


def select_samples(samples, limit, seed):
    """固定种子抽样，优先覆盖类别并避免小样本重复来源组；0 表示全量。"""
    if not limit:
        return sorted(samples, key=lambda s: s['image'])
    candidates = sorted(samples, key=lambda s: s['image'])
    random.Random(seed).shuffle(candidates)
    classes = lambda s: {x['category'] for x in parse_answer(s['answer'])['obstacles']}
    frequencies = Counter(c for s in candidates for c in classes(s))
    chosen, groups, covered = [], set(), set()
    for category in sorted(frequencies, key=lambda c: (frequencies[c], c)):
        if category in covered or len(chosen) >= limit:
            continue
        available = [s for s in candidates if s['group'] not in groups and category in classes(s)]
        if available:
            s = max(available, key=lambda s: len(classes(s) - covered))
            chosen.append(s); groups.add(s['group']); covered.update(classes(s))
    for s in candidates:
        if len(chosen) >= limit:
            break
        if s['group'] not in groups:
            chosen.append(s); groups.add(s['group'])
    if len(chosen) != limit:
        raise ValueError(f'只有 {len(chosen)} 个独立组，请减小 limit 或设为 0')
    return chosen


def make_processor(cfg):
    from transformers import AutoProcessor
    return AutoProcessor.from_pretrained(cfg['model'], local_files_only=True,
                                        min_pixels=cfg['min_pixels'], max_pixels=cfg['max_pixels'])


def encode_sample(processor, sample, cfg):
    """保留完整答案；核对模板前缀后屏蔽用户、图像和 padding 的损失。"""
    import torch
    from PIL import Image
    image = Path(cfg['image_root']) / sample['image']
    if digest(image) != sample['sha256']:
        raise ValueError('图片哈希发生变化: ' + str(image))
    messages = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': sample['question']}]}]
    prompt = processor.apply_chat_template(messages, tokenize=False, add_generation_prompt=True)
    full = processor.apply_chat_template(messages + [{'role': 'assistant', 'content': sample['answer']}],
                                         tokenize=False, add_generation_prompt=False)
    with Image.open(image) as im:
        rgb = im.convert('RGB')
        encoded = processor(text=[full], images=[rgb], return_tensors='pt', padding=False)
        prefix = processor(text=[prompt], images=[rgb], return_tensors='pt', padding=False)['input_ids']
    length = prefix.shape[1]
    ids = encoded['input_ids']
    if ids.shape[1] > cfg['max_tokens']:
        raise ValueError(f'{image.name}: {ids.shape[1]} Token 超过 max_tokens={cfg["max_tokens"]}；不截断答案')
    if length == 0 or length >= ids.shape[1] or not torch.equal(prefix, ids[:, :length]):
        raise ValueError('聊天模板的用户前缀与完整序列不匹配')
    labels = ids.clone()
    labels[:, :length] = -100
    labels[encoded['attention_mask'] == 0] = -100
    encoded['labels'] = labels
    return encoded


def answer_loss(model, encoded, device):
    """单样本连续回答后缀；只投影所需位置，减少大词表 logits 内存。"""
    import torch
    import torch.nn.functional as F
    batch = {k: v.to(device) for k, v in encoded.items()}
    labels = batch.pop('labels')
    if labels.ndim != 2 or labels.shape[0] != 1:
        raise ValueError('answer_loss 只支持 batch_size=1')
    count = int((labels != -100).sum())
    if count < 1 or not bool((labels[:, -count:] != -100).all()) or bool((labels[:, :-count] != -100).any()):
        raise ValueError('仅支持 batch_size=1、无 padding、连续回答后缀')
    with torch.autocast(device_type=device.type, dtype=torch.bfloat16):
        output = model(**batch, use_cache=False, logits_to_keep=count + 1)
        logits = output.logits[:, :-1, :].float()
        loss = F.cross_entropy(logits.reshape(-1, logits.shape[-1]), labels[:, -count:].reshape(-1))
    if not bool(torch.isfinite(loss)):
        raise FloatingPointError('回答损失为 NaN/Inf，停止训练')
    return loss, count


def make_model(cfg, device='cuda:0'):
    import torch
    from peft import LoraConfig, get_peft_model
    from transformers import Qwen3VLForConditionalGeneration
    base = Qwen3VLForConditionalGeneration.from_pretrained(
        cfg['model'], local_files_only=True, torch_dtype=torch.bfloat16,
        attn_implementation=cfg['attention'], low_cpu_mem_usage=True)
    # 精确限定语言层，禁止把视觉注意力层或 merger 包括进来。
    targets = [name for name, module in base.named_modules()
               if name.startswith('model.language_model.layers.')
               and name.rsplit('.', 1)[-1] in {'q_proj', 'k_proj', 'v_proj', 'o_proj'}
               and isinstance(module, torch.nn.Linear)]
    expected = base.config.text_config.num_hidden_layers * 4
    if len(targets) != expected:
        raise ValueError(f'LoRA 目标层数量异常: {len(targets)}，预期 {expected}')
    model = get_peft_model(base, LoraConfig(r=cfg['rank'], lora_alpha=cfg['alpha'],
        lora_dropout=cfg['dropout'], target_modules=targets, bias='none', task_type='CAUSAL_LM'))
    if any(p.requires_grad and ('.language_model.layers.' not in n or 'lora_' not in n)
           for n, p in model.named_parameters()):
        raise ValueError('检测到适配器以外的可训练参数')
    model.config.use_cache = False
    if cfg['gradient_checkpointing']:
        model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={'use_reentrant': False})
        model.enable_input_require_grads()
    model.to(device)
    model.print_trainable_parameters()
    return model, targets


def save_adapter(model, processor, destination, state):
    """只保存适配器与处理器；不复制基础权重，不将此称为完整断点续训。"""
    stage = Path(tempfile.mkdtemp(prefix='.saving_', dir=destination.parent))
    old = destination.with_name(destination.name + '.previous')
    try:
        model.save_pretrained(stage, safe_serialization=True)
        processor.save_pretrained(stage)
        write_json(stage / 'training_state.json', state)
        if old.exists():
            if not destination.exists():
                old.rename(destination)
            else:
                shutil.rmtree(old)
        if destination.exists():
            destination.rename(old)
        try:
            stage.rename(destination)
        except BaseException:
            if old.exists() and not destination.exists():
                old.rename(destination)
            raise
        if old.exists():
            shutil.rmtree(old)
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def check_resources():
    check_yolo_training()
    try:
        with urllib.request.urlopen('http://127.0.0.1:11434/api/ps', timeout=3) as response:
            if json.load(response).get('models'):
                raise RuntimeError('Ollama 仍有模型驻留，请先结束推理并卸载模型，再启动训练')
    except urllib.error.URLError as exc:
        if not isinstance(exc.reason, ConnectionRefusedError) and getattr(exc.reason, 'errno', None) != errno.ECONNREFUSED:
            raise RuntimeError('无法确认 Ollama 驻留状态') from exc
    import torch
    if not torch.cuda.is_available() or not torch.cuda.is_bf16_supported():
        raise RuntimeError('需要支持 BF16 的 CUDA；不自动回退 CPU/FP16')


def train(cfg, selected, processor, run, device=None):
    import torch
    from tqdm import tqdm
    from transformers import get_cosine_schedule_with_warmup
    device = torch.device('cuda:0') if device is None else device
    random.seed(cfg['seed']); torch.manual_seed(cfg['seed']); torch.cuda.manual_seed_all(cfg['seed'])
    print('正在加载基座模型和 LoRA…', flush=True)
    model, targets = make_model(cfg, device)
    write_json(run / 'lora_targets.json', targets)
    parameters = [p for p in model.parameters() if p.requires_grad]
    optimizer = torch.optim.AdamW(parameters, lr=cfg['learning_rate'], weight_decay=cfg['weight_decay'])
    per_epoch = math.ceil(len(selected['train']) / cfg['accumulation'])
    total_steps = per_epoch * cfg['epochs']
    if cfg['max_steps']:
        total_steps = min(total_steps, cfg['max_steps'])
    planned_epochs = math.ceil(total_steps / per_epoch)
    scheduler = get_cosine_schedule_with_warmup(optimizer, int(total_steps * cfg['warmup_ratio']), total_steps)
    state = {'status': 'running', 'step': 0, 'epoch': 0, 'best_val_loss': None,
             'best_step': None, 'best_epoch': None,
             'planned_steps': total_steps, 'checkpoint_kind': 'adapter_only', 'error': None}
    started = time.monotonic()
    show_bar = sys.stdout.isatty()
    quick_samples = selected.get('val_quick', [])

    def save(name):
        save_adapter(model, processor, run / name, state.copy())

    def validate(samples, kind, checkpoint, writer):
        label = '快速验证' if kind == 'quick' else '全量复核'
        title = f'{label}（第 {checkpoint["step"]} 步）'
        total, tokens = 0.0, 0
        val_started = time.monotonic()
        if not show_bar:
            print(f'{title}，共 {len(samples)} 张', flush=True)
        was_training = model.training
        model.eval()
        try:
            with torch.no_grad(), tqdm(samples, desc=title, unit='张', file=sys.stdout,
                                       dynamic_ncols=True, disable=not show_bar) as progress:
                for sample in progress:
                    loss, count = answer_loss(model, encode_sample(processor, sample, cfg), device)
                    total += loss.item() * count
                    tokens += count
        finally:
            model.train(was_training)
        val_loss = total / tokens
        elapsed = time.monotonic() - val_started
        writer.writerow(dict(step=checkpoint['step'], epoch=checkpoint['epoch'], kind=kind,
                             evaluated_at_step=state['step'], images=len(samples), val_loss=val_loss, elapsed_s=elapsed))
        validation_log.flush()
        print(f'{title}完成，用时 {tqdm.format_interval(elapsed)}，val_loss={val_loss:.5f}', flush=True)
        return val_loss

    def retain_candidate(loss, candidates, epoch):
        limit = cfg['quick_val_candidates']
        if len(candidates) == limit and loss >= candidates[-1][0]:
            return
        folder = run / 'candidates' / f'epoch_{epoch + 1:03d}'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'step_{state["step"]:06d}'
        save_adapter(model, processor, path, dict(state, quick_val_loss=loss))
        candidates.append((loss, path))
        candidates.sort(key=lambda candidate: (candidate[0], candidate[1]))
        if len(candidates) > limit:
            _, rejected = candidates.pop()
            shutil.rmtree(rejected)

    def check_full(checkpoint, writer):
        loss = validate(selected['val'], 'full', checkpoint, writer)
        if state['best_val_loss'] is None or loss < state['best_val_loss']:
            best = dict(best_val_loss=loss, best_step=checkpoint['step'], best_epoch=checkpoint['epoch'])
            save_adapter(model, processor, run / 'best', dict(checkpoint, **best))
            state.update(best)
        return loss

    def review_candidates(candidates, writer):
        if not candidates:
            return
        from peft import get_peft_model_state_dict, set_peft_model_state_dict
        from safetensors.torch import load_file

        # 按 PEFT 格式原位替换 LoRA 参数，复核后恢复轮末权重及原优化器参数对象。
        latest = {key: value.detach().to('cpu', copy=True)
                  for key, value in get_peft_model_state_dict(model).items()}
        try:
            for _, path in candidates:
                adapter = load_file(str(path / 'adapter_model.safetensors'))
                if adapter.keys() != latest.keys() or any(adapter[k].shape != v.shape for k, v in latest.items()):
                    raise ValueError(f'候选适配器权重与当前模型不匹配: {path}')
                result = set_peft_model_state_dict(model, adapter)
                if result.unexpected_keys:
                    raise ValueError(f'候选适配器存在未加载权重: {result.unexpected_keys}')
                check_full(read_json(path / 'training_state.json'), writer)
        finally:
            set_peft_model_state_dict(model, latest)

    with ((run / 'loss.csv').open('w', newline='', encoding='utf-8') as stream,
          (run / 'validation.csv').open('w', newline='', encoding='utf-8') as validation_log):
        writer = csv.DictWriter(stream, fieldnames=['step', 'epoch', 'train_loss', 'val_loss', 'learning_rate', 'grad_norm', 'elapsed_s'])
        validation_writer = csv.DictWriter(validation_log, fieldnames=['step', 'epoch', 'kind', 'evaluated_at_step',
                                                                      'images', 'val_loss', 'elapsed_s'])
        writer.writeheader(); stream.flush()
        validation_writer.writeheader(); validation_log.flush()
        try:
            model.train()
            if quick_samples:
                state['baseline_quick_val_loss'] = validate(quick_samples, 'quick', state, validation_writer)
                write_json(run / 'summary.json', state)
            for epoch in range(planned_epochs):
                candidates = []
                order = selected['train'].copy()
                random.Random(cfg['seed'] + epoch).shuffle(order)
                epoch_label = f'{epoch + 1}/{planned_epochs}'
                epoch_steps = min(per_epoch, total_steps - state['step'])
                epoch_images = min(len(order), epoch_steps * cfg['accumulation'])
                epoch_started = time.monotonic()
                with tqdm(total=epoch_images, desc=f'训练 {epoch_label}', unit='张', file=sys.stdout,
                          dynamic_ncols=True, disable=not show_bar) as progress:
                    for start in range(0, epoch_images, cfg['accumulation']):
                        window = order[start:start + cfg['accumulation']]
                        optimizer.zero_grad(set_to_none=True)
                        mean_loss = 0.0
                        for index, s in enumerate(window, 1):
                            loss, _ = answer_loss(model, encode_sample(processor, s, cfg), device)
                            mean_loss += loss.item() / len(window)
                            (loss / len(window)).backward()
                            del loss
                            if index < len(window):
                                progress.update(1)
                        grad_norm = torch.nn.utils.clip_grad_norm_(parameters, cfg['max_grad_norm'], error_if_nonfinite=True)
                        rate = optimizer.param_groups[0]['lr']
                        optimizer.step(); scheduler.step(); optimizer.zero_grad(set_to_none=True)
                        images_done = start + len(window)
                        state.update(step=state['step'] + 1, epoch=epoch + images_done / len(order))
                        progress.set_postfix_str(f'loss={mean_loss:.5f} lr={rate:.3g}', refresh=False)
                        progress.update(1)
                        if not show_bar:
                            elapsed = time.monotonic() - epoch_started
                            remaining = elapsed / images_done * (epoch_images - images_done)
                            print(f'训练 {epoch_label} {images_done}/{epoch_images} 张 '
                                  f'step {state["step"]}/{total_steps} '
                                  f'[{tqdm.format_interval(elapsed)}<{tqdm.format_interval(remaining)}, '
                                  f'{images_done / max(elapsed, 1e-9):.2f}张/s] loss={mean_loss:.5f} lr={rate:.3g}', flush=True)
                        at_end = images_done == epoch_images
                        val_loss = None
                        if at_end:
                            progress.close()
                            # 复核耗时较长，先保存轮末训练权重。
                            save('last')
                            val_loss = check_full(state, validation_writer)
                            review_candidates(candidates, validation_writer)
                        elif quick_samples and start // cfg['accumulation'] + 1 in cfg['quick_val_steps']:
                            with tqdm.external_write_mode(file=sys.stdout):
                                quick_loss = validate(quick_samples, 'quick', state, validation_writer)
                                retain_candidate(quick_loss, candidates, epoch)
                        writer.writerow(dict(step=state['step'], epoch=state['epoch'], train_loss=mean_loss,
                            val_loss=val_loss, learning_rate=rate, grad_norm=float(grad_norm), elapsed_s=time.monotonic() - started))
                        stream.flush()
                        write_json(run / 'summary.json', state)
                        if not at_end and state['step'] % cfg['save_steps'] == 0:
                            save('last')
            state['status'] = 'complete'
            save('last')
        except BaseException as exc:
            state.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=repr(exc))
            # last 始终是先前成功落盘的版本；失败时不覆盖它。
            raise
        finally:
            state['elapsed_s'] = time.monotonic() - started
            state['peak_cuda_allocated_bytes'] = torch.cuda.max_memory_allocated() if device.type == 'cuda' else 0
            write_json(run / 'summary.json', state)
    print(f'训练、验证与保存共用时 {tqdm.format_interval(state["elapsed_s"])}', flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=VLM / 'config/train_lora.yaml')
    parser.add_argument('--profile', choices=['smoke', 'small', 'full'], default='smoke')
    parser.add_argument('--max-steps', type=int, help='最多优化器更新次数；0 按 epochs 训练')
    parser.add_argument('--run-name', help='新实验名称；已存在目录拒绝覆盖')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--prepare-only', action='store_true', help='校验数据并编码所选图片，不加载模型权重或训练')
    modes.add_argument('--report-only', type=Path, metavar='RUN_DIR', help='从已完成的实验目录重新生成报告和曲线')
    args = parser.parse_args(argv)
    if args.report_only is not None:
        run = args.report_only.resolve()
        if not run.is_relative_to(ROOT):
            parser.error('实验目录必须位于 agri_vision 项目内')
        print(f'训练报告 {generate_training_report(run)}', flush=True)
        return
    cfg = load_config(args.config, args.profile, args.max_steps)
    if args.run_name and (not re.fullmatch(r'[A-Za-z0-9_.-]+', args.run_name) or args.run_name in ('.', '..')):
        parser.error('run-name 只能包含字母、数字、下划线、点和连字符')
    os.environ['HF_HUB_OFFLINE'] = '1'
    os.environ['TRANSFORMERS_OFFLINE'] = '1'
    os.environ.setdefault('HF_HOME', str(VLM / 'weights/.hf_cache'))
    os.environ['TOKENIZERS_PARALLELISM'] = 'false'
    all_samples = load_data(Path(cfg['data']), Path(cfg['image_root']))
    selected = {s: select_samples(rows, cfg[s + '_limit'], cfg['seed']) for s, rows in all_samples.items()}
    if cfg['quick_val_steps']:
        selected['val_quick'] = select_samples(selected['val'], cfg['quick_val_limit'], cfg['seed'])
    processor = make_processor(cfg)
    for split, rows in selected.items():
        classes = Counter(x['category'] for s in rows for x in parse_answer(s['answer'])['obstacles'])
        pool_size = len(selected['val']) if split == 'val_quick' else len(all_samples[split])
        print(f'{split}: {len(rows)}/{pool_size} 张，{len({s["group"] for s in rows})} 组，类别条目 {dict(classes)}', flush=True)
        if split == 'val_quick':
            continue  # 快速验证是已检查的验证集子集。
        if args.prepare_only:
            maximum, minimum = 0, cfg['max_tokens']
            for s in rows:
                encoded = encode_sample(processor, s, cfg)
                maximum = max(maximum, encoded['input_ids'].shape[1])
                minimum = min(minimum, int((encoded['labels'] != -100).sum()))
            print(f'编码通过：最长 {maximum} Token，最少 {minimum} 个回答监督 Token', flush=True)
    if args.prepare_only:
        print('只读准备检查完成，未加载模型权重、未开始训练。')
        return
    check_resources()
    output = Path(cfg['output'])
    if not output.is_relative_to(ROOT):
        raise ValueError('训练产物必须位于 agri_vision 项目目录内')
    output.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(output).free < 1024 ** 3:
        raise RuntimeError('可用磁盘不足 1 GiB')
    with (output / '.training.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        name = args.run_name or args.profile + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        run = output / name
        run.mkdir(exist_ok=False)
        (run / '.tmp').mkdir()
        os.environ['TMPDIR'] = str(run / '.tmp')
        tempfile.tempdir = str(run / '.tmp')
        from importlib.metadata import version
        write_json(run / 'metadata.json', {'config': cfg, 'schema': SCHEMA,
            'versions': {p: version(p) for p in ('torch', 'transformers', 'peft', 'accelerate')},
            'code_sha256': {str(p.relative_to(VLM)): digest(p) for p in
                (Path(__file__), VLM / 'inference/infer_image.py', VLM / 'inference/infer_batch.py')},
            'data_sha256': {str(p): digest(p) for p in
                (Path(cfg['data']) / 'train.json', Path(cfg['data']) / 'val.json', Path(cfg['image_root']) / 'split_manifest.json')},
            'base_weights_sha256': digest(Path(cfg['model']) / 'model.safetensors')})
        write_json(run / 'samples.json', selected)
        write_json(run / 'summary.json', {'status': 'loading_model', 'step': 0})
        print('实验目录:', run, flush=True)
        try:
            train(cfg, selected, processor, run)
        except BaseException as exc:
            state = read_json(run / 'summary.json')
            state.update(status='interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed', error=repr(exc))
            write_json(run / 'summary.json', state)
            raise
        try:
            print(f'训练报告 {generate_training_report(run)}', flush=True)
        except Exception as exc:
            print(f'训练已完成，生成报告失败（可用 --report-only 重试）\n{exc}', file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
