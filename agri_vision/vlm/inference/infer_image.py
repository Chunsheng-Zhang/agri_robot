#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
农业机器人 VLM 单张图片推理程序

模型：Qwen3-VL-2B-Instruct
推理框架：Ollama

功能：
1. 默认图片推理
2. 手动指定图片
3. YOLO训练进程强制检查
4. 农业场景视觉理解
5. 推理性能统计
6. JSON结果保存

运行：
python3 -B inference/infer_image.py

指定图片：
python3 -B inference/infer_image.py --image /path/to/image.jpg
"""

import argparse
import base64
import hashlib
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit, urlunsplit

from datetime import datetime
from pathlib import Path

import yaml


# ==================================================
# 1. 项目路径
# ==================================================

BASE_DIR = Path(__file__).resolve().parents[1]

CONFIG_PATH = BASE_DIR / "config" / "vlm.yaml"
PROMPT_PATH = BASE_DIR / "prompts" / "agri_scene.txt"

# 单图、批量及评分共用这些规则，集中在现有入口中，不依赖额外公共模块。
SCHEMA_VERSION = "agri_obstacles_v1"
CLASSES = ["people", "mop", "mechanics", "spatula", "rocks", "mower", "goats", "cow"]
POSITIONS = ["left", "center", "right"]
SCHEMA = {
    "type": "object", "additionalProperties": False,
    "properties": {"obstacles": {
        "type": "array", "maxItems": len(CLASSES) * len(POSITIONS),
        "items": {
            "type": "object", "additionalProperties": False,
            "properties": {
                "category": {"type": "string", "enum": CLASSES},
                "count": {"type": "integer", "minimum": 1},
                "position": {"type": "string", "enum": POSITIONS}},
            "required": ["category", "count", "position"]}},
    },
    "required": ["obstacles"]}
SCENE_SCHEMA = SCHEMA
QUESTION = ("识别农业障碍物，以JSON格式输出obstacles数组。每个元素包含category、count和position。"
            "position使用left、center或right。相同类别及相同位置的目标合并统计。不要输出额外解释。")


def build_prompt(question=QUESTION):
    return (question + "\n允许的category仅为：" + ", ".join(CLASSES)
            + "。位置按目标检测框中心的图像横坐标等分为left、center、right，边界1/3归center，2/3归right。"
              "count为正整数，相同category和position只出现一次；没有可确认目标则输出{\"obstacles\":[]}。"
              "只输出JSON，不要Markdown或解释，不报告距离、速度、运动状态或可通行结论。")


def validate_answer(value):
    if not isinstance(value, dict) or set(value) != {"obstacles"} or not isinstance(value["obstacles"], list):
        raise ValueError("仅允许包含obstacles数组的JSON对象")
    if len(value["obstacles"]) > len(CLASSES) * len(POSITIONS):
        raise ValueError("obstacles条目超过类别和位置组合数")
    seen = set()
    for item in value["obstacles"]:
        if not isinstance(item, dict) or set(item) != {"category", "count", "position"}:
            raise ValueError("每项必须且只能包含category、count、position")
        if item["category"] not in CLASSES or item["position"] not in POSITIONS:
            raise ValueError("类别或位置不在规定枚举内")
        if type(item["count"]) is not int or item["count"] < 1:
            raise ValueError("count必须为正整数")
        key = (item["category"], item["position"])
        if key in seen:
            raise ValueError("相同类别和位置必须合并计数")
        seen.add(key)
    return value


def strict_json(text):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("JSON存在重复字段: " + key)
            result[key] = value
        return result

    def invalid(value):
        raise ValueError("JSON不允许非有限数: " + value)

    return json.loads(text, object_pairs_hook=unique, parse_constant=invalid)


def parse_answer(text):
    return validate_answer(strict_json(text))


def canonical_answer(value):
    validate_answer(value)
    items = sorted(value["obstacles"], key=lambda x: (CLASSES.index(x["category"]), POSITIONS.index(x["position"])))
    ordered = [{"category": x["category"], "count": x["count"], "position": x["position"]} for x in items]
    return json.dumps({"obstacles": ordered}, ensure_ascii=False, separators=(",", ":"))


def inspect_response(text, done, done_reason):
    complete = done is True and done_reason == "stop"
    result = {"json_parse_valid": False, "schema_valid": False,
              "generation_complete": complete, "prediction": None, "parse_error": None}
    try:
        value = strict_json(text)
        result["json_parse_valid"] = True
        validate_answer(value)
        result["schema_valid"] = True
        if not complete:
            raise ValueError("生成未完整结束或达到Token上限")
        result["prediction"] = value
    except (ValueError, TypeError) as exc:
        result["parse_error"] = str(exc)
    return result


# ==================================================
# 2. 读取配置文件
# ==================================================

def load_config(path=CONFIG_PATH):

    if not path.is_file():
        raise FileNotFoundError(
            f"配置文件不存在: {path}"
        )

    with path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f)

    if not isinstance(config, dict):
        raise ValueError("YAML配置格式错误")

    required = ["model", "api", "inference", "input", "output"]

    for key in required:
        if key not in config:
            raise ValueError(f"配置文件缺少字段: {key}")

    return config


def load_prompt():

    if not PROMPT_PATH.is_file():
        raise FileNotFoundError(
            f"Prompt文件不存在: {PROMPT_PATH}"
        )

    prompt = PROMPT_PATH.read_text(
        encoding="utf-8"
    ).strip()

    if not prompt:
        raise ValueError("Prompt文件为空")

    return prompt


# ==================================================
# 3. YOLO训练进程检查
# ==================================================

def check_yolo_training():

    """
    检查是否存在AgriObstacles YOLO训练进程。

    只要检测到训练脚本仍在运行，就禁止启动VLM。
    不提供绕过选项。
    """

    current_pid = os.getpid()
    training_processes = []

    for process in Path("/proc").iterdir():

        if not process.name.isdigit():
            continue

        pid = int(process.name)

        if pid == current_pid:
            continue

        try:
            arguments = (
                process / "cmdline"
            ).read_bytes().split(b"\x00")
            arguments = [a.decode("utf-8", errors="replace") for a in arguments if a]

        except OSError:
            continue

        # 只匹配实际Python脚本参数，避免把查询命令、父shell等误判为训练。
        if (arguments and Path(arguments[0]).name.startswith("python")
                and any(Path(a).name == "train_agriobstacles.py" for a in arguments[1:])):

            training_processes.append({
                "pid": pid,
                "command": " ".join(arguments)
            })

    if training_processes:

        print("\n" + "=" * 55)
        print("检测到YOLO训练进程，禁止启动VLM！")
        print("=" * 55)

        for process in training_processes:
            print("PID:", process["pid"])
            print("命令:", process["command"])

        print("\n请等待YOLO训练结束后再运行VLM。")

        raise SystemExit(2)

    print("YOLO训练检查通过：未检测到训练进程。")


# ==================================================
# 4. 确定输入图片
# ==================================================

def resolve_image_path(args, config):

    """
    命令行指定图片优先级高于YAML默认图片。
    """

    if args.image is not None:

        image_path = args.image.expanduser()

    else:

        default_image = Path(config["input"]["image"])

        if not default_image.is_absolute():
            image_path = BASE_DIR / default_image
        else:
            image_path = default_image

    image_path = image_path.resolve()

    if not image_path.is_file():
        raise FileNotFoundError(
            f"图片不存在: {image_path}"
        )

    allowed_formats = {
        ".jpg", ".jpeg", ".png", ".webp"
    }

    if image_path.suffix.lower() not in allowed_formats:
        raise ValueError(
            "图片格式不支持，仅支持 JPG、JPEG、PNG、WEBP"
        )

    return image_path


# ==================================================
# 5. 图片编码
# ==================================================

def encode_image(image_path):

    image_bytes = image_path.read_bytes()

    if not image_bytes:
        raise ValueError("图片文件为空")

    from PIL import Image
    with Image.open(image_path) as decoded:
        decoded.verify()

    image_base64 = base64.b64encode(
        image_bytes
    ).decode("utf-8")

    image_sha256 = hashlib.sha256(
        image_bytes
    ).hexdigest()

    return {
        "base64": image_base64,
        "sha256": image_sha256,
        "size": len(image_bytes)
    }


def api_request(config, endpoint=None, payload=None):
    """预检只访问元数据；不会自动下载模型或启动系统服务。"""
    parts = urlsplit(config["api"]["url"])
    if parts.scheme != "http" or parts.hostname not in {"localhost", "127.0.0.1", "::1"}:
        raise ValueError("当前原型仅允许本机Ollama HTTP接口")
    if parts.path != "/api/generate" or parts.query or parts.fragment or parts.username:
        raise ValueError("api.url须为本机 /api/generate 地址")
    url = urlunsplit((parts.scheme, parts.netloc, endpoint or parts.path, "", ""))
    request = urllib.request.Request(url, data=None if payload is None else
                                     json.dumps(payload).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
    # 本机请求不经过环境变量配置的HTTP代理。
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(request, timeout=10 if endpoint else config["api"]["timeout"]) as response:
            data = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f"Ollama HTTP {exc.code}: {exc.read().decode(errors='replace')}") from exc
    except (urllib.error.URLError, TimeoutError) as exc:
        raise RuntimeError(f"Ollama请求失败或超时: {exc}") from exc
    if not isinstance(data, dict) or data.get("error"):
        raise RuntimeError(f"Ollama返回错误: {data}")
    return data


def preflight(config):
    version = api_request(config, "/api/version")["version"]
    numbers = tuple(int(n) for n in re.findall(r"\d+", version)[:3])
    if numbers < (0, 12, 7):
        raise RuntimeError(f"Ollama {version}不支持Qwen3-VL，至少需要0.12.7")
    models = api_request(config, "/api/tags").get("models", [])
    found = next((m for m in models if config["model"] in (m.get("name"), m.get("model"))), None)
    if found is None:
        raise RuntimeError(f"本地未找到模型，请先运行 ollama pull {config['model']}")
    print("Ollama版本:", version, "模型已在本地:", config["model"])
    return {"ollama_version": version, "model_digest": found.get("digest"),
            "model_details": found.get("details", {})}


def load_yolo_context(path, image_path):
    data = json.loads(path.read_text(encoding="utf-8"))
    digest = hashlib.sha256(image_path.read_bytes()).hexdigest()
    if data.get("source_sha256") != digest:
        raise ValueError("YOLO结果的图片SHA256与当前图片不一致，拒绝混用")
    detections = data.get("detections")
    if not isinstance(detections, list):
        raise ValueError("YOLO结果缺少detections列表")
    clean = []
    for item in detections:
        bbox, confidence = item.get("xyxy_pixels"), item.get("confidence")
        if (not isinstance(item.get("class_name"), str)
                or not isinstance(bbox, list) or len(bbox) != 4
                or not all(type(v) in (int, float) and math.isfinite(v) for v in bbox)
                or bbox[2] <= bbox[0] or bbox[3] <= bbox[1]
                or type(confidence) not in (int, float) or not 0 <= confidence <= 1):
            raise ValueError("YOLO检测结果包含无效类别、置信度或坐标")
        clean.append({"class_name": item["class_name"], "confidence": confidence,
                      "xyxy_pixels": bbox})
    return {"file": str(path.resolve()), "image_sha256": digest,
            "weights": data.get("weights"), "weights_sha256": data.get("weights_sha256"),
            "detections": clean}


def parse_scene(text):
    return parse_answer(text)


# ==================================================
# 6. Ollama视觉推理
# ==================================================

def infer_image(image_path, config, prompt, structured=False):

    parameters = config["inference"]

    image = encode_image(image_path)

    payload = {

        "model": config["model"],

        "prompt": prompt,

        "images": [
            image["base64"]
        ],

        "stream": False,

        "keep_alive": parameters["keep_alive"],

        "options": {

            "temperature": parameters["temperature"],

            "top_p": parameters["top_p"],

            "top_k": parameters["top_k"],

            "num_ctx": parameters["num_ctx"],

            "num_predict": parameters["num_predict"],

            "seed": parameters["seed"]
        }
    }

    if structured:
        payload["format"] = SCENE_SCHEMA

    print("\n========== 推理信息 ==========")
    print("模型:", config["model"])
    print("图片:", image_path)
    print("图片大小:", round(image["size"] / 1024, 2), "KB")
    print("正在调用Ollama...")

    start = time.perf_counter()

    result = api_request(config, payload=payload)

    elapsed = time.perf_counter() - start

    if not isinstance(result.get("response"), str) or not result["response"].strip():
        raise RuntimeError(
            f"Ollama返回结果异常: {result}"
        )

    # 性能指标
    eval_count = result.get("eval_count", 0)

    eval_duration = (
        result.get("eval_duration", 0) / 1e9
    )

    metrics = {

        "wall_time_s": round(elapsed, 4),

        "total_duration_s": round(
            result.get("total_duration", 0) / 1e9, 4
        ),

        "load_duration_s": round(
            result.get("load_duration", 0) / 1e9, 4
        ),

        "prompt_eval_duration_s": round(
            result.get("prompt_eval_duration", 0) / 1e9, 4
        ),

        "prompt_eval_count": result.get(
            "prompt_eval_count", 0
        ),

        "eval_duration_s": round(
            eval_duration, 4
        ),

        "eval_count": eval_count,

        "tokens_per_second": round(
            eval_count / eval_duration, 2
        ) if eval_duration > 0 else None
    }

    return {

        "timestamp": datetime.now().astimezone().isoformat(),

        "model": config["model"],

        "image": str(image_path),

        "image_sha256": image["sha256"],

        "image_size_bytes": image["size"],

        "prompt": prompt,

        "parameters": parameters,

        "response": result["response"],

        "done_reason": result.get("done_reason"),

        "done": result.get("done"),

        "status": "complete" if result.get("done") is True and result.get("done_reason") == "stop"
                  else "incomplete",

        "metrics": metrics
    }


# ==================================================
# 7. 保存推理结果
# ==================================================

def save_result(record, config):

    output_dir = Path(
        config["output"]["directory"]
    )

    if not output_dir.is_absolute():
        output_dir = BASE_DIR / output_dir

    output_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    image_name = Path(
        record["image"]
    ).stem

    output_file = output_dir / (
        f"{image_name}_{timestamp}.json"
    )

    output_file.write_text(

        json.dumps(
            record,
            ensure_ascii=False,
            indent=2
        ),

        encoding="utf-8"
    )

    return output_file


# ==================================================
# 8. 主程序
# ==================================================

def main():

    parser = argparse.ArgumentParser(
        description="农业机器人Qwen3-VL图片理解程序"
    )

    parser.add_argument(
        "--image",
        type=Path,
        default=None,
        help="指定图片路径；不指定则使用YAML默认图片"
    )

    parser.add_argument("--config", type=Path, default=CONFIG_PATH, help="使用指定配置文件")
    parser.add_argument("--check", action="store_true", help="只检查图片、服务和模型，不加载推理")
    parser.add_argument("--yolo-json", type=Path, help="同一图片的YOLO detections.json")
    parser.add_argument("--task", default="未提供作业路径、机具宽度、深度或运动状态。", help="当前作业描述")
    parser.add_argument("--structured", action=argparse.BooleanOptionalAction, default=None,
                        help="默认Schema约束；--no-structured测试模型自行生成JSON")
    parser.add_argument("--max-tokens", type=int, help="覆盖最大输出Token数")

    args = parser.parse_args()

    # 第一步：强制检查YOLO训练状态
    check_yolo_training()

    # 第二步：读取配置和Prompt
    config = load_config(args.config.expanduser().resolve())
    structured = config["output"].get("structured", True) if args.structured is None else args.structured
    if args.max_tokens is not None:
        if args.max_tokens <= 0:
            parser.error("--max-tokens须为正数")
        config["inference"]["num_predict"] = args.max_tokens

    prompt = build_prompt(load_prompt())

    # 第三步：确定图片路径
    image_path = resolve_image_path(
        args, config
    )
    environment = preflight(config)
    encode_image(image_path)
    yolo = load_yolo_context(args.yolo_json, image_path) if args.yolo_json else None
    if args.check:
        print("图片检查通过:", image_path)
        print("YOLO辅助结果:", len(yolo["detections"]) if yolo else "未提供")
        return
    prompt += "\n\n当前作业上下文：\n" + args.task
    if yolo:
        prompt += ("\nYOLO辅助检测（可能存在误检漏检，须结合图像，不能直接照抄）：\n"
                   + json.dumps(yolo["detections"], ensure_ascii=False))

    print("\n" + "=" * 55)
    print("农业机器人视觉语言模型")
    print("=" * 55)

    # 第四步：执行推理
    record = infer_image(
        image_path,
        config,
        prompt,
        structured=structured
    )
    record.update(environment=environment, task=args.task, yolo_context=yolo,
                  advisory_only=True)
    record.update(inspect_response(record["response"], record["done"], record["done_reason"]),
                  output_schema=SCHEMA_VERSION, schema_constrained=structured)
    if record["prediction"] is None:
        record.update(status="invalid_output", validation_error=record["parse_error"])

    # 第五步：显示回答
    print("\n========== VLM结构化识别结果 ==========")
    print(record["response"])
    if record["status"] != "complete":
        print("注意：回答未通过完整性检查，不能作为有效场景结果。", record.get("validation_error", ""))

    # 第六步：显示性能
    print("\n========== 推理性能指标 ==========")

    print(
        json.dumps(
            record["metrics"],
            ensure_ascii=False,
            indent=2
        )
    )

    # 第七步：保存结果
    if config["output"]["save_result"]:

        output_file = save_result(
            record,
            config
        )

        print("\n结果已保存:", output_file)

    if record["status"] != "complete":
        raise SystemExit(3)
    print("\nVLM推理完成。")


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        print("\n用户中断推理。")
        sys.exit(130)

    except Exception as e:
        print(f"\n程序执行失败: {e}")
        sys.exit(1)
