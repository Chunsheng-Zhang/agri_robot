import json
import random
import math
from pathlib import Path
from collections import defaultdict, Counter

import cv2

# ==============================
# 1. 路径及参数配置
# ==============================

BASE_DIR = Path(__file__).resolve().parent.parent

RAW_DIR = BASE_DIR / "datasets/raw/AgriObstacles"

OUTPUT_DIR = BASE_DIR / "data_processing/results/agriobstacles"

SAMPLE_NUM = 30
SEED = 42

OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

# ==============================
# 2. 读取 COCO 标注
# ==============================

json_files = list(RAW_DIR.rglob("coco_info.json"))

if len(json_files) != 1:
    raise RuntimeError(
        f"预期找到1个标注文件，实际找到{len(json_files)}个"
    )

json_path = json_files[0]
image_dir = json_path.parent.parent / "Images"

with open(json_path, encoding="utf-8") as f:
    data = json.load(f)

categories = {
    c["id"]: c["name"]
    for c in data["categories"]
}

annotations = defaultdict(list)

for ann in data["annotations"]:
    annotations[ann["image_id"]].append(ann)

print("标注文件:", json_path)
print("图片目录:", image_dir)

# ==============================
# 3. 检查图片及标注
# ==============================

valid_samples = []
errors = Counter()
class_counts = Counter()

for info in data["images"]:

    filename = info["file_name"]
    image_id = info["id"]
    image_path = image_dir / filename

    if not image_path.is_file():
        errors["缺失图片"] += 1
        continue

    image = cv2.imread(str(image_path))

    if image is None:
        errors["损坏图片"] += 1
        continue

    height, width = image.shape[:2]

    if width != info["width"] or height != info["height"]:
        errors["图片尺寸不一致"] += 1
        continue

    image_annotations = annotations[image_id]

    if not image_annotations:
        errors["无目标标注"] += 1
        continue

    valid_boxes = []
    invalid_image = False

    for ann in image_annotations:

        bbox = ann.get("bbox")
        cid = ann.get("category_id")

        if cid not in categories:
            errors["未知类别"] += 1
            invalid_image = True
            continue

        if not isinstance(bbox, list) or len(bbox) != 4:
            errors["标注格式错误"] += 1
            invalid_image = True
            continue

        if not all(
            isinstance(v, (int, float))
            and math.isfinite(v)
            for v in bbox
        ):
            errors["标注数值错误"] += 1
            invalid_image = True
            continue

        x, y, w, h = bbox

        if (
            x < 0 or y < 0
            or w <= 0 or h <= 0
            or x + w > width
            or y + h > height
        ):
            errors["标注框越界或尺寸异常"] += 1
            invalid_image = True
            continue

        valid_boxes.append(ann)

    if invalid_image or not valid_boxes:
        continue

    valid_samples.append((image_path, valid_boxes))

    for ann in valid_boxes:
        class_counts[ann["category_id"]] += 1

# ==============================
# 4. 输出统计结果
# ==============================

print("\n" + "=" * 50)
print("数据集检查结果")
print("=" * 50)

print("JSON记录图片:", len(data["images"]))
print("通过基础检查的图片:", len(valid_samples))
print("有效标注框:", sum(class_counts.values()))

print("\n异常统计:")

for name, count in errors.items():
    print(f"  {name}: {count}")

print("\n有效类别统计:")

for cid, name in categories.items():
    print(f"  {cid}: {name}: {class_counts[cid]}")

# ==============================
# 5. 随机抽取图片
# ==============================

random.seed(SEED)

samples = random.sample(
    valid_samples,
    min(SAMPLE_NUM, len(valid_samples))
)

colors = [
    (0, 255, 0),
    (0, 165, 255),
    (255, 0, 0),
    (255, 0, 255),
    (0, 255, 255)
]

# ==============================
# 6. 绘制原始标注框
# ==============================

saved_count = 0

for index, (image_path, anns) in enumerate(samples):

    image = cv2.imread(str(image_path))

    if image is None:
        continue

    for ann in anns:

        x, y, w, h = ann["bbox"]
        cid = ann["category_id"]

        x1, y1 = int(x), int(y)
        x2, y2 = int(x + w), int(y + h)

        color = colors[cid % len(colors)]
        label = categories[cid]

        cv2.rectangle(
            image,
            (x1, y1),
            (x2, y2),
            color,
            2
        )

        cv2.putText(
            image,
            label,
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            color,
            2
        )

    output_path = OUTPUT_DIR / (
        f"{index + 1:03d}_{image_path.name}"
    )

    if cv2.imwrite(str(output_path), image):
        saved_count += 1
        print("已保存:", output_path.name)
    else:
        print("保存失败:", output_path)

# ==============================
# 7. 保存数据检查报告
# ==============================

report = {
    "annotation_file": str(json_path),
    "total_json_images": len(data["images"]),
    "valid_images": len(valid_samples),
    "valid_boxes": sum(class_counts.values()),
    "errors": dict(errors),
    "categories": {
        name: class_counts[cid]
        for cid, name in categories.items()
    },
    "visualized_images": saved_count
}

with open(
    OUTPUT_DIR / "inspection_report.json",
    "w",
    encoding="utf-8"
) as f:
    json.dump(report, f, indent=4, ensure_ascii=False)

print("\n" + "=" * 50)
print("可视化完成")
print("生成图片数量:", saved_count)
print("保存目录:", OUTPUT_DIR)
print("原始数据未修改")
