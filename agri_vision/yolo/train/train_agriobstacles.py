"""AgriObstacles 首轮微调入口，默认运行2轮小样本试训练。

从项目根目录执行：
    bash agri_vision/yolo/run_yolo26.sh -B agri_vision/yolo/train/train_agriobstacles.py
完整数据训练：
    bash agri_vision/yolo/run_yolo26.sh -B agri_vision/yolo/train/train_agriobstacles.py --profile full
支持 --epochs、--imgsz、--batch、--workers 和 --device 覆盖配置。
"""

import argparse
import contextlib
import csv
import hashlib
import json
import math
import os
import random
import shutil
import sys
import tempfile
import time
import traceback
from collections import Counter
from datetime import datetime
from pathlib import Path

import yaml


BASE_DIR = Path(__file__).resolve().parents[2]


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


class Tee:
    def __init__(self, console, logfile):
        self.console, self.logfile = console, logfile

    def write(self, value):
        self.console.write(value)
        self.logfile.write(value)
        self.logfile.flush()
        return len(value)

    def flush(self):
        self.console.flush()
        self.logfile.flush()

    def __getattr__(self, name):
        return getattr(self.console, name)


def select_subset(rows, split, count, seed, names):
    """只在既有集合内部抽样，先覆盖每类，再随机补齐数量。"""
    candidates = [row for row in rows if row["split"] == split]
    if count <= 0 or count > len(candidates):
        raise ValueError(f"{split}抽样数量须在1～{len(candidates)}之间")
    rng = random.Random(seed)
    rng.shuffle(candidates)
    selected, selected_paths = [], set()
    frequencies = Counter(cid for row in candidates for cid in set(row["classes"]))
    for cid in sorted(range(len(names)), key=lambda c: frequencies[c]):
        if frequencies[cid] == 0:
            raise ValueError(f"{split}缺少类别 {names[cid]}")
        if any(cid in row["classes"] for row in selected):
            continue
        row = next(row for row in candidates if cid in row["classes"])
        selected.append(row)
        selected_paths.add(row["output_image"])
    if len(selected) > count:
        raise ValueError("子集数量不足以覆盖所有类别")
    for row in candidates:
        if len(selected) == count:
            break
        if row["output_image"] not in selected_paths:
            selected.append(row)
            selected_paths.add(row["output_image"])
    for row in selected:
        if not Path(row["output_image"]).is_file():
            raise FileNotFoundError(row["output_image"])
    return selected


def prepare_environment(run):
    # 配置和缓存集中在本轮目录，IPC临时目录使用短路径以满足Unix socket长度限制。
    locations = {"YOLO_CONFIG_DIR": "config", "MPLCONFIGDIR": "cache/matplotlib",
                 "XDG_CACHE_HOME": "cache", "TORCH_HOME": "cache/torch",
                 "CUDA_CACHE_PATH": "cache/cuda"}
    for variable, relative in locations.items():
        folder = run / relative
        folder.mkdir(parents=True, exist_ok=True)
        os.environ[variable] = str(folder)
    temporary = BASE_DIR.parent / ".runtime/vtmp"
    temporary.mkdir(parents=True, exist_ok=True)
    os.environ["TMPDIR"] = str(temporary)
    tempfile.tempdir = str(temporary)
    os.environ["YOLO_OFFLINE"] = "true"
    os.environ["YOLO_AUTOINSTALL"] = "false"
    os.environ["MPLBACKEND"] = "Agg"
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(BASE_DIR / "yolo/packages"))
    config_dir = run / "config/Ultralytics"
    config_dir.mkdir(parents=True, exist_ok=True)
    settings = json.loads((BASE_DIR / "yolo/config/Ultralytics/settings.json").read_text())
    for key in ("sync", "clearml", "comet", "dvc", "mlflow", "raytune", "tensorboard", "wandb"):
        settings[key] = False
    settings.update(datasets_dir=str(BASE_DIR / "datasets"), weights_dir=str(BASE_DIR / "yolo/weights"),
                    runs_dir=str(BASE_DIR / "yolo/runs"), api_key="", openai_api_key="")
    save_json(config_dir / "settings.json", settings)
    # 本机DejaVu字体作为绘图字体，沿用库的查找文件名，避免首次运行下载字体。
    font = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    if font.is_file():
        shutil.copy2(font, config_dir / "Arial.ttf")


def train(run, config, profile_name, parameters, summary):
    prepare_environment(run)
    import torch
    import ultralytics
    from ultralytics import YOLO

    torch.set_num_threads(2)
    if parameters["device"] != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("CUDA不可用，请检查Jetson设备访问权限，或显式指定 --device cpu")
    data_path = (BASE_DIR / config["data"]).resolve()
    weights = (BASE_DIR / config["model"]).resolve()
    if not data_path.is_file() or not weights.is_file():
        raise FileNotFoundError("数据配置或预训练权重不存在")
    dataset = yaml.safe_load(data_path.read_text())
    summary.update(torch_version=torch.__version__, ultralytics_version=ultralytics.__version__,
                   ultralytics_path=ultralytics.__file__, weights_sha256=sha256(weights),
                   dataset_yaml_sha256=sha256(data_path),
                   split_manifest_sha256=sha256(data_path.parent / "split_manifest.json"))
    if profile_name == "smoke":
        rows = json.loads((data_path.parent / "split_manifest.json").read_text())
        selected = []
        subset_config = {"path": dataset["path"], "nc": dataset["nc"], "names": dataset["names"]}
        for split in ("train", "val"):
            items = select_subset(rows, split, config["profiles"][profile_name][split + "_images"],
                                  parameters["seed"], dataset["names"])
            listing = run / f"{split}_subset.txt"
            listing.write_text("\n".join(row["output_image"] for row in items) + "\n", encoding="utf-8")
            subset_config[split] = str(listing)
            selected.extend(items)
            summary[split + "_subset"] = {
                "images": len(items), "sources": dict(Counter(row["source"] for row in items)),
                "class_boxes": dict(Counter(cid for row in items for cid in row["classes"]))}
        save_json(run / "subset_manifest.json", selected)
        data_path = run / "subset_data.yaml"
        data_path.write_text(yaml.safe_dump(subset_config, sort_keys=False), encoding="utf-8")
    summary["training_data"] = str(data_path)
    if torch.cuda.is_available() and parameters["device"] != "cpu":
        torch.cuda.reset_peak_memory_stats()
        summary["gpu"] = torch.cuda.get_device_name(0)
    model = YOLO(str(weights), task="detect")
    model.train(data=str(data_path), project=str(run), name="training", exist_ok=False, **parameters)
    actual = Path(model.trainer.save_dir)
    with (actual / "results.csv").open(newline="") as stream:
        results = [{key.strip(): value.strip() for key, value in row.items()} for row in csv.DictReader(stream)]
    if len(results) != parameters["epochs"]:
        # full配置可按patience提前停止，仍保留实际完成轮数。
        if profile_name == "smoke":
            raise RuntimeError(f"试训练未完成指定轮数: {len(results)}")
    if not results:
        raise RuntimeError("训练结果CSV为空")
    for row in results:
        for key, value in row.items():
            if key != "epoch" and not math.isfinite(float(value)):
                raise RuntimeError(f"训练结果包含非有限数值: {key}={value}")
    for name in ("best.pt", "last.pt"):
        checkpoint = actual / "weights" / name
        if not checkpoint.is_file():
            raise FileNotFoundError(checkpoint)
        restored = YOLO(str(checkpoint), task="detect")
        if restored.names != dataset["names"]:
            raise RuntimeError(f"保存权重的类别映射不一致: {checkpoint}")
    summary.update(status="complete", completed_epochs=len(results), final_epoch=results[-1],
                   training_dir=str(actual), best_weights=str(actual / "weights/best.pt"),
                   last_weights=str(actual / "weights/last.pt"))
    if torch.cuda.is_available() and parameters["device"] != "cpu":
        summary["peak_cuda_allocated_mib"] = round(torch.cuda.max_memory_allocated() / 1024**2, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", choices=("smoke", "full"), default="smoke")
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("agriobstacles.yaml"))
    for name in ("epochs", "batch", "imgsz", "workers"):
        parser.add_argument("--" + name, type=int)
    parser.add_argument("--device", help="默认0，CPU检查可指定cpu")
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    parameters = {**config["common"], **config["profiles"][args.profile]["parameters"]}
    for key in ("epochs", "batch", "imgsz", "workers", "device"):
        value = getattr(args, key)
        if value is not None:
            parameters[key] = value
    if any(parameters[key] <= 0 for key in ("epochs", "batch", "imgsz")) or parameters["workers"] < 0:
        parser.error("epochs、batch、imgsz须为正数，workers须非负")
    runs = BASE_DIR / "yolo/runs"
    runs.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=f"agriobstacles_{args.profile}_{datetime.now():%Y%m%d_%H%M%S}_", dir=runs))
    summary = {"status": "running", "profile": args.profile, "parameters": parameters,
               "started_at": datetime.now().astimezone().isoformat(), "run_dir": str(run),
               "script_sha256": sha256(Path(__file__)), "config_sha256": sha256(args.config),
               "purpose": "训练验证保存链路检查" if args.profile == "smoke" else "完整数据首轮微调"}
    save_json(run / "summary.json", summary)
    (run / "requested_config.yaml").write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8")
    start = time.monotonic()
    try:
        with (run / "console.log").open("w", encoding="utf-8", buffering=1) as log:
            with contextlib.redirect_stdout(Tee(sys.stdout, log)), contextlib.redirect_stderr(Tee(sys.stderr, log)):
                print("本轮输出:", run, flush=True)
                train(run, config, args.profile, parameters, summary)
    except BaseException as exc:
        summary.update(status="interrupted" if isinstance(exc, KeyboardInterrupt) else "failed",
                       error=repr(exc), traceback=traceback.format_exc())
        raise
    finally:
        summary["elapsed_seconds"] = round(time.monotonic() - start, 2)
        summary["finished_at"] = datetime.now().astimezone().isoformat()
        save_json(run / "summary.json", summary)
    print("完成，汇总:", run / "summary.json", flush=True)


if __name__ == "__main__":
    main()
