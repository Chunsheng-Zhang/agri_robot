"""检查 AgriObstacles，按来源和类别平衡分组，再转换为 YOLO 检测数据。

预检查（只写独立报告，不复制数据）::
    python3 data_processing/prepare_agriobstacles.py --dry-run

生成数据集（默认复制图片，拒绝覆盖已有目录）::
    python3 data_processing/prepare_agriobstacles.py

可选 --groups-csv 指定 source,filename,group 三列。已确认共享背景、视频
片段或素材的图片填写同一个 group。原始帧与增强版本始终绑定。
"""

import argparse
import csv
import hashlib
import json
import math
import os
import random
import re
import shutil
import tempfile
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml


BASE_DIR = Path(__file__).resolve().parent.parent
RATIOS = {"train": .70, "val": .15, "test": .15}
EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp"}
CLASS_ORDER = ["people", "mop", "mechanics", "spatula", "rocks", "mower", "goats", "cow"]


def file_hash(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def normalize_class(name):
    if not isinstance(name, str) or not name.strip():
        raise ValueError("类别名须为非空字符串")
    return re.sub(r"\s+", "_", name.strip().lower())


def name_group(filename, source):
    stem = Path(filename).stem.lower()
    if source == "real":
        match = re.fullmatch(r"(frame\d+)(?:_(.+))?", stem)
        if match:
            kind = "original_name" if match[2] is None else "suffixed_name"
            return f"{source}/{match[1]}", kind, "frame_name"
    match = re.match(r"^([a-z]+\d+)_", stem)
    if match:
        return f"{source}/{match[1]}", "unknown", "prefix_heuristic"
    return f"{source}/{stem}", "unknown", "filename_only"


def load_overrides(path):
    if path is None:
        return {}
    result = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not {"source", "filename", "group"}.issubset(reader.fieldnames or []):
            raise ValueError("分组CSV需要source,filename,group三列")
        for row in reader:
            key = (row["source"].strip().lower(), row["filename"].strip())
            value = row["group"].strip()
            if not all(key) or not value or key in result:
                raise ValueError(f"空值或重复分组记录: {key}")
            result[key] = value
    return result


def read_coco(raw):
    files = []
    for path in sorted(raw.rglob("*.json")):
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, dict) and {"images", "annotations", "categories"} <= data.keys():
            for key in ("images", "annotations", "categories"):
                if not isinstance(data[key], list):
                    raise ValueError(f"{path}: {key}须为列表")
            for key in ("images", "annotations", "categories"):
                ids = [item["id"] for item in data[key]]
                if any(type(value) is not int for value in ids) or len(set(ids)) != len(ids):
                    raise ValueError(f"{path}: {key}存在无效或重复ID")
            image_ids = {item["id"] for item in data["images"]}
            if any(ann.get("image_id") not in image_ids for ann in data["annotations"]):
                raise ValueError(f"{path}: 存在引用未知图片ID的标注")
            files.append((path, data))
    if not files:
        raise ValueError(f"未找到COCO标注: {raw}")
    return files


def collect_samples(coco_files, class_to_id, overrides):
    samples, issues, source_audit = [], [], {}
    used_overrides = set()
    for json_path, data in coco_files:
        source_dir = json_path.parent.parent
        source = source_dir.name.lower()
        image_dir = source_dir / "Images"
        index = defaultdict(list)
        for path in sorted(image_dir.rglob("*")):
            if path.is_file() and path.suffix.lower() in EXTENSIONS:
                index[path.name].append(path)
        if not index:
            raise ValueError(f"图片目录为空或不存在: {image_dir}")
        categories = {c["id"]: class_to_id[normalize_class(c["name"])] for c in data["categories"]}
        annotations = defaultdict(list)
        for ann in data["annotations"]:
            annotations[ann["image_id"]].append(ann)
        audit_key = str(json_path)
        referenced = {Path(i["file_name"]).name for i in data["images"]}
        source_audit[audit_key] = {
            "source": source, "annotation_sha256": file_hash(json_path),
            "json_images": len(data["images"]), "json_boxes": len(data["annotations"]),
            "disk_images": sum(map(len, index.values())),
            "unreferenced_images": [str(p) for name, paths in index.items()
                                    if name not in referenced for p in paths],
        }
        print(f"检查 {source}: {len(data['images'])}条图片记录", flush=True)
        for info in sorted(data["images"], key=lambda item: (str(item["file_name"]), item["id"])):
            filename = Path(info["file_name"]).name
            candidates = index.get(filename, [])
            reason = None
            if len(candidates) != 1:
                reason = "missing_image" if not candidates else "ambiguous_image"
            else:
                image = cv2.imread(str(candidates[0]), cv2.IMREAD_COLOR)
                if image is None:
                    reason = "broken_image"
                elif (image.shape[1], image.shape[0]) != (info.get("width"), info.get("height")):
                    reason = "size_mismatch"
            if reason:
                issues.append({"reason": reason, "source": source, "filename": filename,
                               "annotation_file": str(json_path)})
                continue
            height, width = image.shape[:2]
            del image
            boxes = []
            for ann in annotations[info["id"]]:
                bbox = ann.get("bbox")
                cid = ann.get("category_id")
                if type(cid) is not int or cid not in categories:
                    reason = "unknown_class"
                elif ann.get("iscrowd", 0):
                    reason = "crowd_annotation"
                elif not isinstance(bbox, list) or len(bbox) != 4:
                    reason = "invalid_bbox"
                elif not all(type(v) in (int, float) and math.isfinite(v) for v in bbox):
                    reason = "invalid_number"
                else:
                    x, y, w, h = bbox
                    if x < 0 or y < 0 or w <= 0 or h <= 0 or x + w > width or y + h > height:
                        reason = "bbox_out_of_bounds"
                    else:
                        boxes.append((categories[cid], x, y, w, h))
                if reason:
                    issues.append({"reason": reason, "source": source, "filename": filename,
                                   "annotation_id": ann["id"], "annotation_file": str(json_path)})
                    break
            if reason or not boxes:
                issues.append({"reason": "excluded_image" if reason else "no_annotations",
                               "source": source, "filename": filename})
                continue
            unique_boxes = sorted(set(boxes))
            if len(unique_boxes) != len(boxes):
                issues.append({"reason": "duplicate_boxes_removed", "source": source,
                               "filename": filename, "count": len(boxes) - len(unique_boxes)})
            labels = []
            for cid, x, y, w, h in unique_boxes:
                values = [(x + w / 2) / width, (y + h / 2) / height, w / width, h / height]
                # 12位有效数字可避免正常小框在固定8位小数下被写成0。
                labels.append(str(cid) + " " + " ".join(format(v, ".12g") for v in values))
            group, kind, basis = name_group(filename, source)
            key = (source, filename)
            override = overrides.get(key)
            if override is not None:
                used_overrides.add(key)
            samples.append({
                "path": str(candidates[0]), "source": source, "filename": filename,
                "name_group": group, "kind": kind, "group_basis": basis,
                "confirmed_group": override, "labels": labels,
                "classes": [box[0] for box in unique_boxes], "boxes": unique_boxes,
                "sha256": file_hash(candidates[0]), "width": width, "height": height,
                "annotation_file": str(json_path), "image_id": info["id"],
            })
    unused = sorted(set(overrides) - used_overrides)
    if unused:
        raise ValueError(f"分组表有{len(unused)}条未匹配有效图片的记录，例如{unused[:3]}")
    return samples, issues, source_audit


def deduplicate_and_group(samples, issues):
    # 同图去重后，仍绑定其所有来源组，避免其增强版本进入另一个集合。
    parent = {}

    def find(key):
        parent.setdefault(key, key)
        if parent[key] != key:
            parent[key] = find(parent[key])
        return parent[key]

    def union(first, second):
        a, b = find(first), find(second)
        parent[max(a, b)] = min(a, b)

    by_hash = defaultdict(list)
    for sample in samples:
        find(sample["name_group"])
        if sample["confirmed_group"] is not None:
            union(sample["name_group"], "confirmed/" + sample["confirmed_group"])
        by_hash[sample["sha256"]].append(sample)
    kept = []
    for digest, items in sorted(by_hash.items()):
        if any(item["boxes"] != items[0]["boxes"] for item in items[1:]):
            issues.append({"reason": "duplicate_annotation_conflict", "sha256": digest,
                           "excluded_images": [{"path": s["path"], "boxes": s["boxes"]} for s in items]})
            continue
        for item in items[1:]:
            union(items[0]["name_group"], item["name_group"])
        # 相同字节且标注一致时，优先保留无增强后缀的文件名用于原图子集。
        chosen = min(items, key=lambda s: (s["kind"] != "original_name", s["path"], s["image_id"]))
        chosen["duplicates"] = [s["path"] for s in items if s is not chosen]
        if len(items) > 1:
            issues.append({"reason": "duplicate_image", "sha256": digest,
                           "kept": chosen["path"], "removed": chosen["duplicates"]})
        kept.append(chosen)
    for sample in kept:
        sample["group"] = find(sample["name_group"])
    return kept


def split_samples(samples, seed):
    """对每个来源分别设70/15/15目标，联合平衡图片数、每类图片数和框数。"""
    groups = defaultdict(list)
    for sample in samples:
        groups[sample["group"]].append(sample)
    if len(groups) < 3:
        raise ValueError("有效组不足3组，无法划分")
    features = []
    for source in sorted({s["source"] for s in samples}):
        features.append((source, "images", -1))
        for cid in sorted({cid for s in samples if s["source"] == source for cid in s["classes"]}):
            features.extend([(source, "class_images", cid), (source, "boxes", cid)])
    feature_index = {feature: i for i, feature in enumerate(features)}
    group_ids = sorted(groups)
    vectors = np.zeros((len(group_ids), len(features)), dtype=float)
    for row, group in enumerate(group_ids):
        for sample in groups[group]:
            source = sample["source"]
            vectors[row, feature_index[source, "images", -1]] += 1
            for cid, count in Counter(sample["classes"]).items():
                vectors[row, feature_index[source, "class_images", cid]] += 1
                vectors[row, feature_index[source, "boxes", cid]] += count
    totals = vectors.sum(axis=0)
    targets = np.array(list(RATIOS.values()))[:, None] * totals
    # 归一化使人数较多的类别不会淹没稀有类，也同时约束每个来源的数量。
    weights = np.array([3. if feature[1] == "images" else 1. for feature in features])
    rarity = (vectors / totals).sum(axis=1)
    best = None
    rng = random.Random(seed)
    for _ in range(32):
        order = sorted(range(len(group_ids)), key=lambda i: -rarity[i] * rng.uniform(.8, 1.2))
        counts = np.zeros_like(targets)
        assigned = [[] for _ in RATIOS]
        for row in order:
            before = (((counts - targets) / np.maximum(targets, 1)) ** 2 * weights).sum(axis=1)
            after = (((counts + vectors[row] - targets) / np.maximum(targets, 1)) ** 2 * weights).sum(axis=1)
            split = int(np.argmin(after - before))
            counts[split] += vectors[row]
            assigned[split].append(row)
        score = float((((counts - targets) / np.maximum(targets, 1)) ** 2 * weights).sum())
        score += 1000 * sum(not rows for rows in assigned)
        score += 1000 * sum(counts[0, i] == 0 for i, f in enumerate(features) if f[1] == "class_images")
        if best is None or score < best[0]:
            best = score, assigned
    # 贪心放置后移动完整组作局部改进，缩小数量和类别比例的偏差。
    allocation = np.empty(len(group_ids), dtype=int)
    for split, rows in enumerate(best[1]):
        allocation[rows] = split
    counts = np.array([vectors[allocation == split].sum(axis=0) for split in range(3)])
    group_counts = np.bincount(allocation, minlength=3)
    class_columns = [i for i, feature in enumerate(features) if feature[1] == "class_images"]
    for _ in range(8):
        changed = False
        order = list(range(len(group_ids)))
        rng.shuffle(order)
        for row in order:
            old = allocation[row]
            if group_counts[old] <= 1:
                continue
            reduced = counts[old] - vectors[row]
            if old == 0 and any(reduced[i] == 0 for i in class_columns):
                continue
            cost = (((counts - targets) / np.maximum(targets, 1)) ** 2 * weights).sum(axis=1)
            added_cost = (((counts + vectors[row] - targets) / np.maximum(targets, 1)) ** 2 * weights).sum(axis=1)
            removed_cost = float((((reduced - targets[old]) / np.maximum(targets[old], 1)) ** 2 * weights).sum())
            changes = added_cost - cost + removed_cost - cost[old]
            changes[old] = 0.
            new = int(np.argmin(changes))
            if changes[new] < -1e-12:
                counts[old] = reduced
                counts[new] += vectors[row]
                group_counts[old] -= 1
                group_counts[new] += 1
                allocation[row] = new
                changed = True
        if not changed:
            break
    assigned = [np.flatnonzero(allocation == split) for split in range(3)]
    splits = {name: sorted([s for row in rows for s in groups[group_ids[row]]],
                          key=lambda s: (s["source"], s["path"]))
              for name, rows in zip(RATIOS, assigned)}
    for name, items in splits.items():
        if not items:
            raise ValueError(f"{name}集合为空，请核查分组")
    all_classes = {cid for s in samples for cid in s["classes"]}
    train_classes = {cid for s in splits["train"] for cid in s["classes"]}
    if train_classes != all_classes:
        raise ValueError("训练集缺类，请核查分组或数据")
    owners, hashes = {}, set()
    for name, items in splits.items():
        for sample in items:
            group = sample["group"]
            if owners.setdefault(group, name) != name or sample["sha256"] in hashes:
                raise ValueError("分组或文件SHA256交集检查失败")
            hashes.add(sample["sha256"])
    return splits


def summarize(items, class_names):
    boxes = Counter(cid for sample in items for cid in sample["classes"])
    images = Counter(cid for sample in items for cid in set(sample["classes"]))
    return {"images": len(items), "boxes": sum(boxes.values()),
            "groups": len({s["group"] for s in items}),
            "filename_kinds": dict(Counter(s["kind"] for s in items)),
            "class_boxes": {name: boxes[cid] for cid, name in enumerate(class_names)},
            "class_images": {name: images[cid] for cid, name in enumerate(class_names)}}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def export_dataset(output, splits, class_names, report, manifest, issues):
    output.parent.mkdir(parents=True, exist_ok=True)
    # 独占预留最终目录，防止并发运行覆盖；产物先在同文件系统临时目录生成。
    output.mkdir()
    stage = None
    try:
        stage = Path(tempfile.mkdtemp(prefix=f".{output.name}-", dir=output.parent))
        for split, items in splits.items():
            (stage / "images" / split).mkdir(parents=True)
            (stage / "labels" / split).mkdir(parents=True)
            for sample in items:
                relative = Path(sample["output_image"]).relative_to(output)
                destination = stage / relative
                shutil.copy2(sample["path"], destination)
                if file_hash(destination) != sample["sha256"]:
                    raise ValueError(f"复制后SHA256不一致（原图可能在处理时发生变化）: {sample['path']}")
                label = stage / "labels" / split / (destination.stem + ".txt")
                label.write_text("\n".join(sample["labels"]) + "\n", encoding="utf-8")
        config = {"path": str(output), "train": "images/train", "val": "images/val",
                  "test": "images/test", "nc": len(class_names), "names": dict(enumerate(class_names))}
        (stage / "data.yaml").write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8")
        # 评估清单使用最终绝对路径，可直接作为Ultralytics的val/test入口。
        for split, items in splits.items():
            subsets = {"all": items}
            for source in sorted({s["source"] for s in items}):
                subsets[source] = [s for s in items if s["source"] == source]
            subsets["real_original_name"] = [s for s in items if s["source"] == "real" and s["kind"] == "original_name"]
            for subset, members in subsets.items():
                if members:
                    (stage / f"{split}_{subset}.txt").write_text(
                        "\n".join(s["output_image"] for s in members) + "\n", encoding="utf-8")
        write_json(stage / "prepare_report.json", report)
        write_json(stage / "split_manifest.json", manifest)
        write_json(stage / "issues.json", issues)
        os.replace(stage, output)
        stage = None
    except BaseException:
        if stage is not None:
            shutil.rmtree(stage)
        output.rmdir()  # 仅删除本次创建的空预留目录。
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--raw-dir", type=Path, default=BASE_DIR / "datasets/raw/AgriObstacles")
    parser.add_argument("--output-dir", type=Path, default=BASE_DIR / "datasets/yolo/AgriObstacles")
    parser.add_argument("--report-dir", type=Path, default=BASE_DIR / "data_processing/results/agriobstacles")
    parser.add_argument("--groups-csv", type=Path)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--dry-run", action="store_true", help="只检查和保存划分报告，不生成YOLO数据集")
    args = parser.parse_args(argv)
    raw, output = args.raw_dir.resolve(), args.output_dir.resolve()
    if not args.dry_run and output.exists():
        parser.error(f"输出已存在，请指定新目录: {output}")
    if raw == output or raw in output.parents or output in raw.parents:
        parser.error("输入输出目录不能相同或互为父子目录")
    coco_files = read_coco(raw)
    names = {normalize_class(c["name"]) for _, d in coco_files for c in d["categories"]}
    class_names = [name for name in CLASS_ORDER if name in names] + sorted(names - set(CLASS_ORDER))
    class_to_id = {name: cid for cid, name in enumerate(class_names)}
    samples, issues, audit = collect_samples(coco_files, class_to_id, load_overrides(args.groups_csv))
    samples = deduplicate_and_group(samples, issues)
    if not samples:
        raise ValueError("无有效样本")
    splits = split_samples(samples, args.seed)
    manifest = []
    for split, items in splits.items():
        for sample in items:
            # 完整哈希为稳定文件名，避免长文件名和截断哈希碰撞。
            filename = sample["source"] + "_" + sample["sha256"] + Path(sample["path"]).suffix.lower()
            sample["output_image"] = str(output / "images" / split / filename)
            manifest.append({**{key: value for key, value in sample.items() if key != "boxes"}, "split": split})
    sources = sorted({s["source"] for s in samples})
    report = {
        "created_at": datetime.now().astimezone().isoformat(), "dry_run": args.dry_run,
        "seed": args.seed, "split_ratio": RATIOS, "raw_dir": str(raw), "output_dir": str(output),
        "split_method": "source_class_image_and_box_balance_32_trials_8_refinement_passes",
        "script_sha256": file_hash(Path(__file__)),
        "groups_csv_sha256": file_hash(args.groups_csv) if args.groups_csv else None,
        "class_mapping": class_to_id, "total": summarize(samples, class_names),
        "source_audit": audit, "issue_counts": dict(Counter(i["reason"] for i in issues)),
        "source_counts": dict(Counter(s["source"] for s in samples)),
        "group_basis": dict(Counter(s["group_basis"] for s in samples)),
        "confirmed_group_images": sum(s["confirmed_group"] is not None for s in samples),
        "splits": {split: {"all": summarize(items, class_names),
                           "by_source": {source: summarize([s for s in items if s["source"] == source], class_names)
                                         for source in sources}}
                   for split, items in splits.items()},
        "limitations": ["原图/带后缀分类根据文件名推断，未核实生成流程。",
                        "文件SHA256检查只识别字节完全一致的图片，不识别重编码或近似图片。",
                        "未提供确认分组时，合成图前缀/文件名分组不能证明背景或前景素材独立。",
                        "真实帧编号分组不能证明不同帧来自独立视频/场景。",
                        "保留已有增强图参与分组评估，另输出无增强后缀图片清单。",
                        "结构检查不能证明图片中的所有目标都已正确标注。"],
    }
    missing_classes = set(class_names) - {class_names[cid] for s in samples for cid in s["classes"]}
    report["classes_without_valid_samples"] = sorted(missing_classes)
    args.report_dir.mkdir(parents=True, exist_ok=True)
    report_dir = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("prepare_%Y%m%d_%H%M%S_"), dir=args.report_dir))
    report["report_dir"] = str(report_dir.resolve())
    report["status"] = "checked" if args.dry_run else "export_pending"
    write_json(report_dir / "prepare_report.json", report)
    write_json(report_dir / "split_manifest.json", manifest)
    write_json(report_dir / "issues.json", issues)
    if not args.dry_run:
        report["status"] = "complete"
        try:
            export_dataset(output, splits, class_names, report, manifest, issues)
        except BaseException as exc:
            report["status"] = "export_failed"
            report["export_error"] = str(exc)
            write_json(report_dir / "prepare_report.json", report)
            raise
        write_json(report_dir / "prepare_report.json", report)
    for split, items in splits.items():
        print(split, len(items), dict(Counter(s["source"] for s in items)), flush=True)
        present = {cid for s in items for cid in s["classes"]}
        missing = [name for cid, name in enumerate(class_names) if cid not in present]
        if missing:
            print(f"WARNING {split}缺少类别: {missing}")
    print("异常统计:", report["issue_counts"])
    print("报告目录:", report_dir)
    if not args.dry_run:
        print("YOLO配置:", output / "data.yaml")


if __name__ == "__main__":
    main()
