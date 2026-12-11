"""使用本地 YOLO 权重识别单张图片，保存带框图片和 JSON 检测结果。

从项目根目录运行：
    bash agri_vision/yolo/run_yolo26.sh -B agri_vision/yolo/inference/predict_image.py 图片路径
默认使用原始 yolo26n.pt，支持 --weights、--imgsz、--conf 和 --device。
"""

import argparse
import hashlib
import json
import os
import sys
import tempfile
from datetime import datetime
from pathlib import Path


BASE_DIR = Path(__file__).resolve().parents[2]


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("image", type=Path, help="需要识别的图片路径")
    parser.add_argument("--weights", type=Path, default=BASE_DIR / "yolo/weights/yolo26n.pt")
    parser.add_argument("--imgsz", type=int, default=640, help="输入目标尺寸，默认640像素")
    parser.add_argument("--conf", type=float, default=0.25, help="置信度阈值，默认0.25")
    parser.add_argument("--device", default="0", help="CUDA设备编号，CPU可指定cpu")
    args = parser.parse_args()
    source, weights = args.image.resolve(), args.weights.resolve()
    if not source.is_file() or not weights.is_file():
        parser.error("图片和权重都必须是已经存在的本地文件")
    if args.imgsz <= 0 or not 0 <= args.conf <= 1:
        parser.error("imgsz须为正数，conf须在0～1之间")

    temporary = BASE_DIR.parent / ".runtime/vtmp"
    temporary.mkdir(parents=True, exist_ok=True)
    os.environ["TMPDIR"] = str(temporary)
    tempfile.tempdir = str(temporary)
    os.environ["YOLO_CONFIG_DIR"] = str(BASE_DIR / "yolo/config")
    os.environ["YOLO_OFFLINE"] = "true"
    os.environ["YOLO_AUTOINSTALL"] = "false"
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(BASE_DIR / "yolo/packages"))

    import cv2
    import torch
    import ultralytics
    from ultralytics import YOLO

    torch.set_num_threads(2)
    if args.device != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("CUDA不可用，请检查Jetson设备访问权限，或指定 --device cpu")
    source_hash, weights_hash = sha256(source), sha256(weights)
    model = YOLO(str(weights), task="detect")
    result = model.predict(source=str(source), imgsz=args.imgsz, conf=args.conf,
                           device=args.device, augment=False, save=False, show=False, verbose=False)[0]
    detections = []
    for box in result.boxes:
        cid = int(box.cls.item())
        detections.append({"class_id": cid, "class_name": result.names[cid],
                           "confidence": float(box.conf.item()),
                           "xyxy_pixels": box.xyxy[0].cpu().tolist()})
    runs = BASE_DIR / "yolo/runs"
    runs.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=f"predict_image_{datetime.now():%Y%m%d_%H%M%S}_", dir=runs))
    annotated = run / "annotated.jpg"
    if not cv2.imwrite(str(annotated), result.plot()):
        raise OSError(f"无法保存识别结果图片: {annotated}")
    summary = {"created_at": datetime.now().astimezone().isoformat(),
               "source": str(source), "source_sha256": source_hash,
               "weights": str(weights), "weights_sha256": weights_hash,
               "ultralytics_version": ultralytics.__version__,
               "class_names": result.names, "original_shape_hw": list(result.orig_shape),
               "parameters": {"imgsz": args.imgsz, "conf": args.conf, "device": args.device, "augment": False},
               "speed_ms": result.speed, "detections": detections, "annotated_image": str(annotated)}
    report = run / "detections.json"
    report.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("权重:", weights)
    print("模型类别数:", len(result.names))
    print("检测目标数:", len(detections))
    for item in detections:
        print(f"{item['class_name']} 置信度={item['confidence']:.4f} 坐标={item['xyxy_pixels']}")
    print("结果图片:", annotated)
    print("检测明细:", report)


if __name__ == "__main__":
    main()
