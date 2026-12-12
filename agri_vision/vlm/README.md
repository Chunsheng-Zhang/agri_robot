# 农业障碍物结构化VLM

默认模型为本机Ollama的`qwen3-vl:2b-instruct`。当前目标是输出固定JSON，单图推理、批量评估和后续微调使用同一个约定，不生成自然语言场景报告。

```json
{"obstacles":[{"category":"people","count":2,"position":"center"}]}
```

`category`只允许`people、mop、mechanics、spatula、rocks、mower、goats、cow`；`count`为正整数；`position`为图像横向三等分的`left、center、right`，按目标框中心决定。相同类别和位置合并计数，无目标输出`{"obstacles":[]}`。JSON不能包含其他字段、Markdown或解释。协议和校验函数集中在`inference/infer_image.py`，批量推理与评分从该文件复用，不再依赖独立的公共模块。

下面命令均在`/home/jetson/agri_robot/agri_vision/vlm`执行。现有推理入口可以直接使用Python；训练依赖位于本目录`packages/`，训练命令使用已有`run_vlm.sh`选择这些依赖，不创建venv，也不替换NVIDIA版PyTorch。

## 单图推理

```bash
python3 -B inference/infer_image.py --check
python3 -B inference/infer_image.py
python3 -B inference/infer_image.py --image /path/to/image.jpg
```

默认图片和参数在`config/vlm.yaml`。模型回答保存在结果记录的`response`，通过完整性与协议校验后另有`prediction`对象。服务错误、无效JSON或Token截断不会作为有效预测；`--yolo-json`可附加同一图片的YOLO预测，图片SHA256必须一致。

## 已有数据与批量评估

数据直接使用`agri_vision/datasets/vlm/AgriObstacles/{train,val,test}.json`，图片引用既有YOLO目录，不重新划分、不复制图片。批量评估只读取每张图的结构化问答，并核对答案与YOLO标签一致。参考答案只用于抽样和评分，不会发送给模型。小样本优先覆盖稀有类别，每组最多选一图；它不是总体准确率的随机估计。

```bash
python3 -B inference/infer_batch.py --prepare-only
python3 -B inference/infer_batch.py
python3 -B evaluation/evaluate.py --run-name qwen3vl2b_val_smoke
```

默认验证集10张，覆盖类别取决于分组约束，参数见`config/evaluation.yaml`。`--limit 0`使用该集合全部图片；`--split test`使用已有测试集。调参和微调迭代使用val，test留作最终评估。

每次新实验使用不同`--run-name`；已存在目录拒绝覆盖。例：

```bash
python3 -B inference/infer_batch.py --run-name qwen_val_v1
python3 -B inference/infer_batch.py --run-name qwen_val_v1 --resume
python3 -B evaluation/evaluate.py --run-name qwen_val_v1
```

结果位于`runs/benchmark/<run-name>/`：`metadata.json`冻结配置、模型摘要、代码和数据指纹；`samples.json`保存选定样本；`predictions.jsonl`逐条落盘；`summary.json`记录进度；评分生成`metrics.json`。同一运行有文件锁，防止并发写入。续跑拒绝配置、代码、模型或样本变化，仅修复最后一行未完成写入，不忽略中间损坏。已经返回但格式错误的回答也算完成一次实验，不会在续跑时悄悄重试。HTTP失败时停止，续跑前应确认服务没有遗留在途推理。

## 格式能力与识别能力分开评价

默认`structured: true`会通过Ollama的JSON Schema约束输出，适合验证程序接入。**这种模式下的高格式合规率不能证明模型通过微调学会了JSON。** 训练前后应使用相同样本、相同提示、相同参数，另测不带Schema约束的模式：

```bash
python3 -B inference/infer_batch.py --no-structured --run-name qwen_val_format_baseline
python3 -B evaluation/evaluate.py --run-name qwen_val_format_baseline
```

不加Schema时仍要求模型输出同一JSON，便于测量它自行遵循格式的能力。不要把带约束的结果与不带约束的结果混作同一项提升。

- `json_syntax_validity`：原始回答是不是合法JSON，包括重复字段与非有限数字检查。
- `schema_validity`：字段、枚举、整数计数和合并规则是否正确。
- `generation_complete_rate`：是否正常结束，未被Token上限截断。
- `output_validity`：同时满足上述条件，可作为预测使用的比例。
- `exact_match_all`：类别、数量和位置全部符合已有标注，忽略键顺序和数组顺序。
- `micro_f1`等：每张图中某个类别是否出现；不衡量数量、位置或框IoU，不等于YOLO mAP。
- 计数、位置MAE仅对有效预测计算，须结合输出有效率理解，不能丢掉失败样本后只报好结果。

这些指标衡量与现有标注的一致性，不是开放场景全部障碍物的真值或可通行判定。现有标注没有涵盖的可见物体可能影响误检统计。

## 结构化微调数据

已有四任务文件继续保留。只含结构化任务的数据已经导出到`datasets/vlm/AgriObstacles/structured/`，类别、数量、位置来自原YOLO标签，没有混入其他三类自然语言答案。原导出脚本已删除，使用现有数据无需重新导出。

该子集包括train 4176、val 871、test 869条问答，每张图一条，仍继承相同YOLO划分。`image`是相对路径；训练数据加载器需使用`dataset_info.json`里的`image_base_path`（现有YOLO目录）解析。输出为image加ShareGPT conversations格式，不能未经适配直接视为某个训练框架的输入。

## LoRA训练入口

`train/train_lora.py`读取`config/train_lora.yaml`和本地`weights/Qwen3-VL-2B-Instruct`。使用BF16原始权重，仅对语言模型各层的`q_proj/k_proj/v_proj/o_proj`添加LoRA；视觉编码器、merger和基础权重冻结。这是BF16 LoRA，不是4位QLoRA，不依赖bitsandbytes。模型加载强制离线，不下载、不安装或升级依赖。图文问答格式参考[千问官方微调说明](https://github.com/QwenLM/Qwen3-VL/tree/main/qwen-vl-finetune)，本入口针对现有单图JSON任务实现。

先运行只读准备检查，核对完整train/val答案与YOLO标签，再编码所选子集；不会加载2B模型权重或训练：

```bash
bash run_vlm.sh -B train/train_lora.py --prepare-only
```

实际短轮训练命令如下；只有执行此命令才会开始更新适配器：

```bash
bash run_vlm.sh -B train/train_lora.py --profile smoke
```

终端分别显示每轮训练和验证的图片进度、速度及时间。`[已用<预计剩余]`按当前阶段速度估算，结束时汇总训练、验证和保存耗时。重定向到日志时，训练时间随每次优化器更新逐行打印。

| 模式 | 训练图片 | 验证图片 | 轮数 | 梯度累积 | 最多优化器更新 |
|---|---:|---:|---:|---:|---:|
| smoke（默认） | 10 | 5 | 1 | 1 | 10 |
| small | 100 | 20 | 1 | 4 | 25 |
| full | 4176（全量） | 871（全量） | 3 | 8 | 1566 |

每次前向一张图；小样本优先覆盖类别，每个来源组最多一张。`--max-steps N`可进一步限制优化器更新次数，实际步数不超过当前模式的轮数上限。图像只做必要缩放和归一化，不做随机增强；完整序列超过`max_tokens`就报错，避免截断JSON。训练仅监督assistant回答及结束标记，用户提示和图像Token不计入损失。末尾不足累积数量的批次按实际样本数归一化。

默认学习率`1e-4`、LoRA rank 16/alpha 32/dropout 0.05，使用梯度检查点、余弦学习率和梯度裁剪。当前NVIDIA Torch的SDPA缺少Transformers调用的`enable_gqa`参数，默认使用`eager`注意力实现。训练过程不读取test问答。

`full` 从验证集固定抽取100张图，优先覆盖类别，每组最多一张。训练前用这批图测基线，每轮在第130、260、390次优化器更新后再次验证。每轮快速验证损失最低的两个候选保存在`candidates/epoch_*/step_*/`，与轮末权重一起用完整871张验证图复核。`best/`按所有全量复核中的最低损失选出，可以对应轮中某一步。继续训练时恢复轮末权重。达到步数上限时也做同样的复核，训练按设定轮数或步数结束。`smoke`和`small`沿用轮末验证。

结果位于`weights/lora/<模式_时间>/`。可用`--run-name`指定新名字，已有目录拒绝覆盖。每次正常完成后可以按这个顺序查看。

1. 用浏览器打开`report.html`，确认更新步数、耗时和最佳权重的步数。`loss_curve.png`用绿线显示同一小验证集的走势（第0步是基线），用橙点显示全量复核；横坐标是被评估的权重步数。下方还有学习率和裁剪前的梯度范数。
2. 优先用`best/`做生成评估。它对应最低全量验证损失，`last/`对应最终一步。比较两次实验时使用相同的验证图片，分别查看 JSON 格式合规率和类别、数量、位置的正确率。
3. 需要核对具体数值、参数和图片时，打开报告底部的原始记录链接。

- `metadata.json`、`samples.json`：配置、版本、基础权重/代码/数据指纹与选定样本。
- `loss.csv`、`summary.json`：训练与验证损失、学习率、梯度范数、进度、失败信息和峰值CUDA分配内存。
- `validation.csv`：每次验证的范围、样本数量、权重步数及实际执行复核的步数。`samples.json`中的`val_quick`记录固定子集。
- `best/`：验证损失最低时的适配器与处理器。
- `last/`：按`save_steps`及轮末保存的最近适配器；正常结束再次保存最终版本。

历史实验的报告可以从已保存的记录补生成，例如：

```bash
bash run_vlm.sh -B train/train_lora.py --report-only weights/lora/small_20261211_193033_587727
```

两份适配器均不包含基础权重或优化器、调度器、随机状态，当前**不支持精确断点续训**。意外退出时保留已成功落盘的版本；保存间隔内的更新可能尚未落盘。训练前检查YOLO训练进程和Ollama模型驻留，并在整个训练期间持锁。需要可用的BF16 CUDA设备，内存是否足够仍需真实2B短轮验证。

训练输出不会自动替换Ollama模型；已有单图/批量推理仍使用`vlm.yaml`中的Ollama模型。适配器需另行接入HF推理或转换部署，不能直接将目录作为Ollama模型名。

所有模型响应仅是结构化观测，不连接车辆控制。RGB-D、目标跟踪和事件触发尚未接入。
