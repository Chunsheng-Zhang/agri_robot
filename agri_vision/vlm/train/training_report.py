"""从一次已完成的 LoRA 训练记录生成本地结果页和曲线图。"""

import csv
import html
import json
import os
import tempfile
from collections import deque
from pathlib import Path


def plot_curves(path, rows, clip_threshold, validations):
    os.environ.setdefault('MPLCONFIGDIR', str(Path(__file__).resolve().parents[1] / 'cache/matplotlib'))
    from matplotlib import font_manager, rc_context
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator

    font = next((entry.name for entry in font_manager.fontManager.ttflist
                 if entry.name.startswith('Noto Sans CJK')), None)
    steps = [int(row['step']) for row in rows]
    train_loss = [float(row['train_loss']) for row in rows]
    quick_points = sorted((int(row['step']), float(row['val_loss'])) for row in validations if row['kind'] == 'quick')
    val_points = sorted((int(row['step']), float(row['val_loss'])) for row in validations if row['kind'] == 'full')
    rates = [float(row['learning_rate']) for row in rows]
    grad_norms = [float(row['grad_norm']) for row in rows]

    with rc_context({'font.family': font or 'DejaVu Sans', 'axes.unicode_minus': False}):
        figure = Figure(figsize=(10, 6.2), layout='constrained', facecolor='#ffffff')
        FigureCanvasAgg(figure)
        grid = figure.add_gridspec(2, 2, height_ratios=[1.55, 1])
        loss_ax = figure.add_subplot(grid[0, :])
        rate_ax = figure.add_subplot(grid[1, 0])
        grad_ax = figure.add_subplot(grid[1, 1])

        smooth = len(steps) >= 30
        loss_ax.plot(steps, train_loss, color='#2066ad', alpha=0.32 if smooth else 1,
                     marker=None if smooth else 'o', markersize=3, label='训练损失' if font else 'Train loss')
        if smooth:
            recent = deque(maxlen=min(25, len(steps) // 4))
            average = []
            for loss in train_loss:
                recent.append(loss)
                average.append(sum(recent) / len(recent))
            loss_ax.plot(steps, average, color='#2066ad', linewidth=2,
                         label=f'{recent.maxlen} 步移动平均' if font else f'{recent.maxlen}-step average')
        if val_points:
            val_steps, val_losses = zip(*val_points)
            loss_ax.plot(val_steps, val_losses, color='#b95000', marker='D', zorder=4,
                         linestyle='none' if quick_points else '-',
                         label=('全量复核' if quick_points else '验证损失') if font else 'Full validation')
        if quick_points:
            quick_steps, quick_losses = zip(*quick_points)
            loss_ax.plot(quick_steps, quick_losses, color='#008075', linestyle='--', marker='o', zorder=3,
                         label='快速验证（含基线）' if font else 'Quick validation + baseline')
        loss_ax.set_ylabel('回答 Token 交叉熵' if font else 'Answer token cross-entropy')
        loss_ax.legend(loc='best', frameon=False, ncol=2)

        rate_ax.plot(steps, rates, color='#217a62', linewidth=1.8)
        rate_ax.set_title('学习率' if font else 'Learning rate', loc='left')
        rate_ax.ticklabel_format(axis='y', style='sci', scilimits=(0, 0))
        grad_ax.plot(steps, grad_norms, color='#6949a6', linewidth=1.3)
        grad_ax.set_title('梯度范数（裁剪前）' if font else 'Gradient norm before clipping', loc='left')
        if clip_threshold is not None:
            grad_ax.axhline(clip_threshold, linestyle='--', color='#667085', linewidth=1,
                            label=f'裁剪阈值 {clip_threshold:g}' if font else f'Clip threshold {clip_threshold:g}')
            grad_ax.legend(loc='best', frameon=False, fontsize=9)

        for axis in (loss_ax, rate_ax, grad_ax):
            axis.set_xlabel('优化器更新步数' if font else 'Optimizer step')
            axis.set_ylim(bottom=0)
            axis.xaxis.set_major_locator(MaxNLocator(integer=True, nbins=8))
            axis.grid(axis='y', alpha=0.22)
            axis.set_axisbelow(True)
            axis.spines[['top', 'right']].set_visible(False)
        figure.savefig(path, dpi=155, format='png')


def generate_training_report(run):
    summary = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    if summary['status'] != 'complete':
        raise ValueError('训练完成后才能生成结果报告')
    with (run / 'loss.csv').open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    if not rows or int(rows[-1]['step']) != summary['step']:
        raise ValueError('loss.csv 的最后一步与训练摘要不一致')
    cfg = json.loads((run / 'metadata.json').read_text(encoding='utf-8'))['config']
    samples = json.loads((run / 'samples.json').read_text(encoding='utf-8'))
    validation_csv = run / 'validation.csv'
    if validation_csv.exists():
        with validation_csv.open(newline='', encoding='utf-8') as stream:
            validations = list(csv.DictReader(stream))
    else:
        validations = [dict(row, kind='full') for row in rows if row['val_loss']]
    full = [row for row in validations if row['kind'] == 'full']
    best = min(full, key=lambda row: float(row['val_loss']), default=None)
    best_value = '暂无验证记录'
    if best is not None:
        best_step = summary.get('best_step', int(best['step']))
        best_value = f'{float(best["val_loss"]):.4f}（第 {best_step} 步）'
    elapsed = round(summary['elapsed_s'])
    hours, remainder = divmod(elapsed, 3600)
    minutes, seconds = divmod(remainder, 60)
    stats = {
        '训练模式': cfg['profile'],
        '训练／验证图片': f'{len(samples["train"])} / {len(samples["val"])} 张',
        '完成轮数': f'{summary["epoch"]:g}',
        '优化器更新': f'{summary["step"]} / {summary["planned_steps"]} 步',
        '最低验证损失': best_value,
        '训练、验证与保存用时': f'{hours:02d}:{minutes:02d}:{seconds:02d}',
        'PyTorch 峰值 CUDA 分配': f'{summary["peak_cuda_allocated_bytes"] / 1024**3:.2f} GiB',
    }
    if 'val_quick' in samples:
        stats['快速验证图片'] = f'{len(samples["val_quick"])} 张'
        stats['全量复核次数'] = f'{len(full)} 次'
        loss_note = '绿线是同一批小验证集上的损失，第 0 步是训练前基线。橙点是全量复核结果，横坐标是被评估的权重步数。'
    else:
        loss_note = '只验证一次时，损失图中只有一个橙色验证点。'
    validation_link = '<a href="validation.csv">每次验证记录</a>' if validation_csv.exists() else ''
    cards = ''.join(f'<div><dt>{label}</dt><dd>{html.escape(str(value))}</dd></div>'
                    for label, value in stats.items())
    name = html.escape(run.name)
    page = f'''<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LoRA 训练报告 · {name}</title>
<style>
body {{margin: 0; background: #f3f6fa; color: #172436; font: 16px/1.55 system-ui, sans-serif;}}
main {{max-width: 1050px; margin: auto; padding: 24px;}}
h1 {{font-size: 1.7rem; margin: 0;}} p {{margin: .5rem 0 1rem;}}
dl {{display: grid; grid-template-columns: repeat(auto-fit, minmax(165px, 1fr)); gap: 10px;}}
dl div, figure {{margin: 0; padding: 12px; border: 1px solid #dce4ee; border-radius: 9px; background: white;}}
dt {{color: #40546d; font-size: .85rem;}} dd {{margin: .25rem 0 0; font-size: 1.1rem; font-weight: 650;}}
figure img {{display: block; width: 100%; height: auto;}} figcaption {{padding: .5rem;}}
a {{color: #19518b;}} nav {{display: flex; flex-wrap: wrap; gap: 1rem;}}
</style>
<main>
<h1>LoRA 训练完成</h1><p>{name}</p>
<dl>{cards}</dl>
<figure>
<a href="loss_curve.png"><img src="loss_curve.png" alt="训练与验证损失、学习率和梯度范数" width="1550" height="961"></a>
<figcaption>{loss_note} 梯度范数记录的是裁剪前的值，超过虚线表示该步会触发梯度裁剪。</figcaption>
</figure>
<p><code>best/</code> 保存最低验证损失对应的适配器，<code>last/</code> 保存最终适配器。要判断 JSON 格式及类别、数量和位置的正确率，需要用验证图片实际生成回答并评分。</p>
<nav><a href="loss_curve.png">打开原图</a><a href="loss.csv">逐步记录</a>{validation_link}<a href="summary.json">训练摘要</a><a href="metadata.json">本次配置</a><a href="samples.json">样本与答案</a></nav>
</main></html>
'''

    # 先在同目录生成完整文件，再发布结果，打开历史报告时不会读到半写入的图。
    with tempfile.TemporaryDirectory(prefix='.report_', dir=run) as tmp:
        stage = Path(tmp)
        plot_curves(stage / 'loss_curve.png', rows, cfg.get('max_grad_norm'), validations)
        (stage / 'report.html').write_text(page, encoding='utf-8')
        (stage / 'loss_curve.png').replace(run / 'loss_curve.png')
        (stage / 'report.html').replace(run / 'report.html')
    return run / 'report.html'
