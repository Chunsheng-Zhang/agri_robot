#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
将已有 YOLO AgriObstacles 数据集转换为
Qwen3-VL 视觉指令微调数据集。

原则：
1. 继承 YOLO 的 train / val / test 划分。
2. 不重新划分，不复制图片。
3. 从 YOLO 标签自动生成问答。
4. 检查跨集合数据泄漏。
5. 不调用任何大语言模型。
"""

import argparse
import hashlib
import json
import math
import re

from collections import Counter
from pathlib import Path
from datetime import datetime

import yaml


# ==================================================
# 1. 路径配置
# ==================================================

BASE_DIR = Path(__file__).resolve().parents[1]

YOLO_DIR = BASE_DIR / "datasets/yolo/AgriObstacles"
VLM_DIR = BASE_DIR / "datasets/vlm/AgriObstacles"

DATA_YAML = YOLO_DIR / "data.yaml"

SPLITS = ["train", "val", "test"]

IMAGE_SUFFIXES = {
    ".jpg", ".jpeg", ".png", ".webp", ".bmp"
}


# ==================================================
# 2. 读取类别名称
# ==================================================

def load_classes():

    with DATA_YAML.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    names = data["names"]

    if isinstance(names, list):
        classes = dict(enumerate(names))

    elif isinstance(names, dict):
        classes = {
            int(k): str(v)
            for k, v in names.items()
        }

    else:
        raise ValueError("data.yaml中的names格式错误")

    return classes


# ==================================================
# 3. 文件哈希
# ==================================================

def file_sha256(path):

    sha = hashlib.sha256()

    with path.open("rb") as f:
        while True:
            chunk = f.read(1024 * 1024)

            if not chunk:
                break

            sha.update(chunk)

    return sha.hexdigest()


# ==================================================
# 4. 原始帧分组检查
# ==================================================

def get_frame_group(image_path, metadata=None):

    if metadata is not None:
        return metadata["group"]

    match = re.search(
        r"(?<![a-z0-9])frame(\d+)(?!\d)",
        image_path.stem.lower()
    )

    if match:
        return f"frame_{int(match.group(1))}"

    return None


def is_original_frame(image_path, metadata=None):

    if metadata is not None:
        return metadata.get("source") == "real" and metadata.get("kind") == "original_name"

    # 支持 frame0089.jpg、real_frame0089.jpg 等命名
    return re.fullmatch(
        r"(?:real[_-]+)?frame\d+",
        image_path.stem,
        flags=re.IGNORECASE
    ) is not None


# ==================================================
# 5. 图像位置判断
# ==================================================

def get_position(x_center):

    if x_center < 1 / 3:
        return "left"

    if x_center < 2 / 3:
        return "center"

    return "right"


# ==================================================
# 6. 读取 YOLO 标注
# ==================================================

def read_yolo_labels(label_path, classes):

    if not label_path.is_file():
        raise FileNotFoundError(
            f"缺少标注文件: {label_path}"
        )

    objects = []

    lines = label_path.read_text(
        encoding="utf-8"
    ).splitlines()

    for line_number, line in enumerate(lines, 1):

        line = line.strip()

        if not line:
            continue

        values = line.split()

        if len(values) != 5:
            raise ValueError(
                f"标签格式错误: {label_path}:{line_number}"
            )

        class_id = int(values[0])

        if class_id not in classes:
            raise ValueError(
                f"未知类别ID: {class_id}, {label_path}"
            )

        x, y, w, h = map(float, values[1:])

        if not all(math.isfinite(v) for v in (x, y, w, h)):
            raise ValueError(
                f"标签含非法数值: {label_path}:{line_number}"
            )

        if not (
            0 <= x <= 1
            and 0 <= y <= 1
            and 0 < w <= 1
            and 0 < h <= 1
        ):
            raise ValueError(
                f"检测框坐标异常: {label_path}:{line_number}"
            )

        objects.append({
            "class_id": class_id,
            "category": classes[class_id],
            "bbox": [x, y, w, h],
            "position": get_position(x)
        })

    return objects


# ==================================================
# 7. 生成一条问答样本
# ==================================================

def make_sample(image_path, question, answer):

    # 相对于 YOLO_DIR 的图片路径
    relative_path = image_path.relative_to(
        YOLO_DIR
    ).as_posix()

    return {
        "image": relative_path,
        "conversations": [
            {
                "from": "human",
                "value": "<image>\n" + question
            },
            {
                "from": "gpt",
                "value": answer
            }
        ]
    }


# ==================================================
# 8. 根据一张图片生成4类问答
# ==================================================

def generate_samples(image_path, objects):

    counts = Counter(
        obj["category"]
        for obj in objects
    )

    position_counts = Counter(
        (obj["category"], obj["position"])
        for obj in objects
    )

    categories = sorted(counts)

    samples = []

    # ----------------------------------------------
    # 任务1：类别识别
    # ----------------------------------------------

    samples.append(
        make_sample(
            image_path,
            "识别图像中属于农业障碍物数据集标注类别的目标，"
            "列出目标类别名称。",
            "、".join(categories)
        )
    )

    # ----------------------------------------------
    # 任务2：数量统计
    # ----------------------------------------------

    count_answer = "；".join(
        f"{category}: {count}个"
        for category, count
        in sorted(counts.items())
    )

    samples.append(
        make_sample(
            image_path,
            "统计图像中各类已定义农业障碍物的数量。",
            count_answer
        )
    )

    # ----------------------------------------------
    # 任务3：图像相对位置
    # ----------------------------------------------

    position_cn = {
        "left": "左侧",
        "center": "中部",
        "right": "右侧"
    }

    position_answer = "；".join(
        f"{category}: "
        f"{position_cn[position]}{count}个"
        for (category, position), count
        in sorted(position_counts.items())
    )

    samples.append(
        make_sample(
            image_path,
            "描述图像中各类农业障碍物的相对位置和数量，"
            "位置分为左侧、中部和右侧。",
            position_answer
        )
    )

    # ----------------------------------------------
    # 任务4：结构化 JSON 输出
    # ----------------------------------------------

    structured_answer = {
        "obstacles": [
            {
                "category": category,
                "count": count,
                "position": position
            }
            for (category, position), count
            in sorted(position_counts.items())
        ]
    }

    samples.append(
        make_sample(
            image_path,
            "识别农业障碍物，以JSON格式输出obstacles数组。"
            "每个元素包含category、count和position。"
            "position使用left、center或right。"
            "相同类别及相同位置的目标合并统计。"
            "不要输出额外解释。",
            json.dumps(
                structured_answer,
                ensure_ascii=False,
                separators=(",", ":")
            )
        )
    )

    return samples


# ==================================================
# 9. 处理数据集
# ==================================================

def build_dataset(classes, original_only=False):

    # 转换后的文件名是哈希，来源、原图标志及增强分组以既有manifest为准。
    manifest = json.loads((YOLO_DIR / "split_manifest.json").read_text(encoding="utf-8"))
    manifest_index = {}
    group_owners = {}
    for row in manifest:
        key = (row["split"], Path(row["output_image"]).name)
        if key in manifest_index or not row.get("group"):
            raise ValueError(f"manifest重复图片或缺少分组: {key}")
        if group_owners.setdefault(row["group"], row["split"]) != row["split"]:
            raise ValueError("manifest存在跨集合分组")
        manifest_index[key] = row

    all_samples = {}
    all_stats = {}

    seen_hashes = {}
    seen_groups = {}

    for split in SPLITS:

        print("\n" + "=" * 55)
        print("处理数据集:", split)
        print("=" * 55)

        image_dir = YOLO_DIR / "images" / split
        label_dir = YOLO_DIR / "labels" / split

        if not image_dir.is_dir():
            raise FileNotFoundError(image_dir)

        if not label_dir.is_dir():
            raise FileNotFoundError(label_dir)

        images = sorted(
            p for p in image_dir.rglob("*")
            if p.is_file()
            and p.suffix.lower() in IMAGE_SUFFIXES
        )

        samples = []
        class_counts = Counter()
        class_image_counts = Counter()

        used_images = 0
        skipped_empty = 0
        skipped_filter = 0

        for index, image_path in enumerate(images, 1):

            metadata = manifest_index.get((split, image_path.name))
            if metadata is None:
                raise ValueError(f"图片不在YOLO manifest中: {image_path}")

            # --------------------------------------
            # 跨数据集完全重复检查
            # --------------------------------------

            digest = file_sha256(image_path)
            if digest != metadata["sha256"]:
                raise ValueError(f"图片内容与YOLO manifest不一致: {image_path}")

            previous = seen_hashes.get(digest)

            if previous and previous[0] != split:
                raise RuntimeError(
                    "发现跨数据集重复图片:\n"
                    f"{previous[0]}: {previous[1]}\n"
                    f"{split}: {image_path}"
                )

            seen_hashes[digest] = (
                split, str(image_path)
            )

            # --------------------------------------
            # 同源 frame 增强图片检查
            # --------------------------------------

            group = get_frame_group(image_path, metadata)

            if group is not None:

                previous = seen_groups.get(group)

                if previous and previous[0] != split:
                    raise RuntimeError(
                        "发现疑似跨集合的同源帧:\n"
                        f"{group}\n"
                        f"{previous[0]}: {previous[1]}\n"
                        f"{split}: {image_path}"
                    )

                seen_groups[group] = (
                    split, str(image_path)
                )

            # --------------------------------------
            # 可选：仅选择原始真实帧
            # --------------------------------------

            if original_only and not is_original_frame(image_path, metadata):
                skipped_filter += 1
                continue

            # --------------------------------------
            # 读取对应的 YOLO 标签
            # --------------------------------------

            relative_image = image_path.relative_to(
                image_dir
            )

            label_path = (
                label_dir / relative_image
            ).with_suffix(".txt")

            objects = read_yolo_labels(
                label_path,
                classes
            )

            # 空标注不等于没有任何障碍物
            # 第一版不生成负样本问答
            if not objects:
                skipped_empty += 1
                continue

            # --------------------------------------
            # 生成 VLM 问答样本
            # --------------------------------------

            samples.extend(
                generate_samples(
                    image_path,
                    objects
                )
            )

            used_images += 1

            class_counts.update(
                obj["category"]
                for obj in objects
            )

            class_image_counts.update({
                obj["category"]
                for obj in objects
            })

            if index % 500 == 0:
                print(
                    f"进度: {index}/{len(images)}",
                    flush=True
                )

        if not samples:
            raise RuntimeError(
                f"{split}没有生成有效问答样本"
            )

        stats = {
            "total_images": len(images),
            "used_images": used_images,
            "skipped_empty_labels": skipped_empty,
            "skipped_by_filter": skipped_filter,
            "qa_samples": len(samples),
            "object_counts": {
                name: class_counts[name]
                for name in classes.values()
            },
            "class_image_counts": {
                name: class_image_counts[name]
                for name in classes.values()
            }
        }

        all_samples[split] = samples
        all_stats[split] = stats

        print("已有图片:", len(images))
        print("使用图片:", used_images)
        print("生成问答:", len(samples))
        print("跳过空标注:", skipped_empty)
        print("筛选排除:", skipped_filter)

    return all_samples, all_stats


# ==================================================
# 10. 保存文件
# ==================================================

def save_dataset(
    all_samples,
    all_stats,
    classes,
    original_only
):

    VLM_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    for split, samples in all_samples.items():

        output_file = VLM_DIR / f"{split}.json"

        output_file.write_text(
            json.dumps(
                samples,
                ensure_ascii=False,
                indent=2
            ),
            encoding="utf-8"
        )

        print("已保存:", output_file)

    dataset_info = {
        "dataset_name": "AgriObstacles-VLM",

        "created_at":
            datetime.now().astimezone().isoformat(),

        "source_dataset": str(YOLO_DIR),

        "image_base_path": str(YOLO_DIR),

        "source_yaml_sha256":
            file_sha256(DATA_YAML),

        "split_policy":
            "inherit_existing_yolo_split",

        "original_only": original_only,

        "classes": classes,

        "qa_per_image": 4,

        "tasks": [
            "category_recognition",
            "object_counting",
            "relative_position",
            "structured_output"
        ],

        "splits": all_stats,

        "total_used_images": sum(
            s["used_images"]
            for s in all_stats.values()
        ),

        "total_qa_samples": sum(
            s["qa_samples"]
            for s in all_stats.values()
        )
    }

    info_file = VLM_DIR / "dataset_info.json"

    info_file.write_text(
        json.dumps(
            dataset_info,
            ensure_ascii=False,
            indent=2
        ),
        encoding="utf-8"
    )

    print("\n========== 数据集统计 ==========")

    print(json.dumps(
        dataset_info,
        ensure_ascii=False,
        indent=2
    ))


# ==================================================
# 11. 主程序
# ==================================================

def main():

    parser = argparse.ArgumentParser(
        description="构建AgriObstacles VLM微调数据集"
    )

    parser.add_argument(
        "--original-only",
        action="store_true",
        help="按YOLO manifest选择真实原图（不重新划分，通常无需启用）"
    )

    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="允许覆盖已有VLM数据集JSON"
    )

    args = parser.parse_args()

    targets = [
        VLM_DIR / f"{split}.json"
        for split in SPLITS
    ] + [
        VLM_DIR / "dataset_info.json"
    ]

    if not args.overwrite:
        for path in targets:
            if path.exists():
                raise FileExistsError(
                    f"文件已存在: {path}\n"
                    "如需重新生成，请添加 --overwrite"
                )

    print("=" * 55)
    print("AgriObstacles VLM 微调数据集构建")
    print("=" * 55)

    classes = load_classes()

    print("\n类别映射:")

    for class_id, name in classes.items():
        print(class_id, ":", name)

    all_samples, all_stats = build_dataset(
        classes,
        original_only=args.original_only
    )

    save_dataset(
        all_samples,
        all_stats,
        classes,
        args.original_only
    )

    print("\nVLM数据集构建完成。")


if __name__ == "__main__":
    main()
