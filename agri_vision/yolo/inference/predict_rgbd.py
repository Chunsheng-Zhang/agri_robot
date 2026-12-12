"""使用 Jetson 上的 YOLO 权重检测实时 RGB-D 画面，在目标框上显示距离。"""

import argparse
from collections import deque
import fcntl
import json
from math import ceil, floor, isfinite
import os
from pathlib import Path
import signal
import sys
import tempfile
from threading import Lock, Thread
from time import monotonic, sleep

import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from agri_vision.rgbd import (
    PAIR_TOLERANCE_NS, YOLO_IMAGE_TOPIC, color_pixels, depth_intrinsics, depth_pixels, frame_from_image, pick_pair,
)


YOLO_DIR = Path(__file__).resolve().parents[1]
DEFAULT_WEIGHTS = YOLO_DIR / 'weights/yolo26n.pt'
# runs/agriobstacles_full_20261211_091134_6xy4p6ar/training/weights/best.pt
FONT_PATH = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
DETECTIONS_TOPIC = '/agri_vision/yolo/detections'


def clip_box(box, width, height):
    if len(box) != 4 or not all(isfinite(value) for value in box):
        return None
    left, top, right, bottom = box
    if right <= left or bottom <= top:
        return None
    x1, y1 = max(0, floor(left)), max(0, floor(top))
    x2, y2 = min(width, ceil(right)), min(height, ceil(bottom))
    return (x1, y1, x2, y2) if x1 < x2 and y1 < y2 else None


def box_distance_m(depth, box, intrinsics):
    """Estimate the distance to the surface occupying the centre of a detection."""
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) // 5, (y2 - y1) // 5
    left, top = x1 + dx, y1 + dy
    roi = depth[top:y2 - dy, left:x2 - dx]
    rows, columns = np.nonzero(roi)
    minimum = max(16, ceil(roi.size * 0.10))
    if rows.size < minimum:
        return None
    values = roi[rows, columns].astype(np.float64)
    median_depth = np.median(values)
    consistent = np.abs(values - median_depth) <= max(70.0, median_depth * 0.07)
    if np.count_nonzero(consistent) < max(minimum, ceil(values.size * 0.6)):
        return None
    fx, fy, cx, cy = intrinsics
    x = (columns[consistent] + left - cx) / fx
    y = (rows[consistent] + top - cy) / fy
    return float(np.median(values[consistent] * np.sqrt(1 + x * x + y * y))) / 1000.0


def detect_and_measure(model, color, depth, camera_info, args):
    bgr = np.ascontiguousarray(color.pixels[:, :, ::-1])
    result = model.predict(source=bgr, imgsz=args.imgsz, conf=args.conf, device=args.device,
                           augment=False, save=False, show=False, verbose=False)[0]
    boxes = result.boxes
    if boxes is None or not len(boxes):
        return []
    width, height, _ = color.layout
    intrinsics = camera_info[1] if depth is not None and camera_info and camera_info[0] == depth.layout else None
    detections = []
    values = zip(boxes.xyxy.cpu().tolist(), boxes.conf.cpu().tolist(), boxes.cls.cpu().tolist())
    for bounding_box, confidence, class_id in values:
        box = clip_box(bounding_box, width, height)
        if box is None or not isfinite(confidence) or not isfinite(class_id):
            continue
        distance = box_distance_m(depth.pixels, box, intrinsics) if intrinsics else None
        cid = int(class_id)
        detections.append({'class_id': cid, 'class_name': result.names[cid],
                           'confidence': round(confidence, 4), 'xyxy_pixels': box,
                           'distance_m': round(distance, 3) if distance is not None else None})
    return detections


def annotate(color, detections, font, no_reading):
    image = Image.fromarray(color.pixels).copy()
    draw = ImageDraw.Draw(image)
    for item in detections:
        left, top, right, bottom = item['xyxy_pixels']
        distance = item['distance_m']
        outline = '#1f824c' if distance is not None else '#9a510e'
        label = f"{item['class_name']}  {item['confidence']:.0%}  "
        label += f'{distance:.2f} m' if distance is not None else no_reading
        text_width = ceil(draw.textlength(label, font=font)) + 10
        label_x, label_y = max(0, min(left, image.width - text_width)), max(0, top - 27)
        draw.rectangle((left, top, right - 1, bottom - 1), outline=outline, width=2)
        draw.rectangle((label_x, label_y, min(image.width - 1, label_x + text_width), label_y + 25), fill=outline)
        draw.text((label_x + 5, label_y + 3), label, fill='white', font=font)
    return image.tobytes()


class CameraInput:
    """Receive full-resolution frames while YOLO runs on a separate thread."""

    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image as RosImage

        self.lock = Lock()
        self.colors = deque(maxlen=12)
        self.depths = deque(maxlen=22)
        self.intrinsics = None
        # The project's Astra publishers offer RELIABLE for both image topics.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions = (
            node.create_subscription(RosImage, '/camera/color/image_raw', self.add_color, qos),
            node.create_subscription(RosImage, '/camera/depth/image_raw', self.add_depth, qos),
            node.create_subscription(CameraInfo, '/camera/depth/camera_info', self.add_camera_info,
                                     qos_profile_sensor_data),
        )

    def add_color(self, message):
        self.add_frame(self.colors, message, color_pixels(message))

    def add_depth(self, message):
        self.add_frame(self.depths, message, depth_pixels(message))

    def add_frame(self, queue, message, pixels):
        if pixels is None:
            return
        frame = frame_from_image(message, pixels, monotonic())
        with self.lock:
            if queue and (queue[-1].layout != frame.layout or (
                    frame.stamp_ns and queue[-1].stamp_ns > frame.stamp_ns + 1_000_000_000)):
                queue.clear()
            queue.append(frame)

    def add_camera_info(self, message):
        with self.lock:
            self.intrinsics = depth_intrinsics(message)

    def latest(self, after):
        with self.lock:
            colors = [frame for frame in self.colors if frame.received > after]
            depths = tuple(self.depths)
            intrinsics = self.intrinsics
        color, depth, status = pick_pair(colors, depths, monotonic())
        return color, depth, status, intrinsics


def run(model, args):
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from sensor_msgs.msg import Image as RosImage
    from std_msgs.msg import String

    font = ImageFont.truetype(str(FONT_PATH), 16) if FONT_PATH.is_file() else ImageFont.load_default()
    no_reading = '暂无读数' if FONT_PATH.is_file() else 'N/A'
    rclpy.init(args=[])
    node = rclpy.create_node('agri_yolo_rgbd')
    executor = SingleThreadedExecutor()
    worker = None
    processed = paired = ranged = 0
    last_receipt = -1.0
    try:
        camera = CameraInput(node)
        image_pub = node.create_publisher(RosImage, YOLO_IMAGE_TOPIC, 3)
        detections_pub = node.create_publisher(String, DETECTIONS_TOPIC, 5)
        executor.add_node(node)

        def receive():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        worker = Thread(target=receive, name='yolo_rgbd_input', daemon=True)
        worker.start()
        print(f'等待相机图像，将发布 {YOLO_IMAGE_TOPIC} 和 {DETECTIONS_TOPIC}', flush=True)
        next_prediction = monotonic()
        next_status = next_prediction + 5.0
        while rclpy.ok() and (not args.max_frames or processed < args.max_frames):
            now = monotonic()
            if not args.quiet and now >= next_status:
                print(f'已推理 {processed} 帧，有配对深度 {paired} 帧，有距离的目标 {ranged} 个', flush=True)
                next_status = now + 5.0
            if now < next_prediction:
                sleep(min(next_prediction - now, 0.05))
                continue
            color, depth, status, intrinsics = camera.latest(last_receipt)
            if color is None:
                sleep(0.025)
                continue
            if status == 'unmatched' and now - color.received < PAIR_TOLERANCE_NS / 1_000_000_000:
                sleep(0.010)
                continue
            last_receipt = color.received
            next_prediction = now + 1 / args.max_fps
            detections = detect_and_measure(model, color, depth, intrinsics, args)
            width, height, frame_id = color.layout
            image = RosImage(width=width, height=height, encoding='rgb8', step=width * 3)
            image.header.frame_id = frame_id
            image.header.stamp.sec, image.header.stamp.nanosec = divmod(color.stamp_ns, 1_000_000_000)
            image.data = annotate(color, detections, font, no_reading)
            report = {
                'frame_id': frame_id, 'rgb_stamp_ns': color.stamp_ns, 'width': width, 'height': height,
                'depth_status': status, 'detections': detections,
            }
            image_pub.publish(image)
            detections_pub.publish(String(data=json.dumps(report, ensure_ascii=False, allow_nan=False)))
            processed += 1
            paired += depth is not None
            ranged += sum(item['distance_m'] is not None for item in detections)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if worker is not None:
            worker.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f'已结束，推理 {processed} 帧，有配对深度 {paired} 帧，有距离的目标 {ranged} 个', flush=True)


def stop_with_web_backend():
    parent = os.environ.get('AGRI_YOLO_WEB_PARENT')
    if parent is None:
        return
    from ctypes import CDLL, get_errno

    # Linux PR_SET_PDEATHSIG also covers an abrupt backend exit.
    if CDLL(None, use_errno=True).prctl(1, signal.SIGKILL, 0, 0, 0) != 0:
        code = get_errno()
        raise OSError(code, os.strerror(code))
    if os.getppid() != int(parent):
        sys.exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, default=DEFAULT_WEIGHTS, help='本地检测权重，默认原始 YOLO26n 权重')
    parser.add_argument('--imgsz', type=int, default=640, help='YOLO 推理输入尺寸')
    parser.add_argument('--conf', type=float, default=0.25, help='最低检测置信度')
    parser.add_argument('--device', default='0', help='CUDA 设备编号，CPU 使用 cpu')
    parser.add_argument('--max-fps', type=float, default=5, help='推理频率上限，不改变相机帧率')
    parser.add_argument('--max-frames', type=int, default=0, help='运行指定帧数后退出，0 表示持续运行')
    parser.add_argument('--quiet', action='store_true', help='只输出启动和结束信息')
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error(f'找不到本地权重 {args.weights}，请用 --weights 指定本地 .pt 权重')
    if args.imgsz < 32 or not 0 <= args.conf <= 1 or not isfinite(args.max_fps) or args.max_fps <= 0 or args.max_frames < 0:
        parser.error('imgsz 至少为 32，conf 须在 0～1 之间，max-fps 为正数，max-frames 为非负整数')

    stop_with_web_backend()
    temporary = ROOT / '.runtime' / 'yolo_rgbd_tmp'
    temporary.mkdir(parents=True, exist_ok=True)
    os.environ['TMPDIR'] = str(temporary)
    tempfile.tempdir = str(temporary)
    os.environ.setdefault('YOLO_CONFIG_DIR', str(YOLO_DIR / 'config'))
    os.environ['YOLO_OFFLINE'] = 'true'
    os.environ['YOLO_AUTOINSTALL'] = 'false'

    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    with (temporary / f'domain-{domain}.lock').open('a') as instance_lock:
        try:
            fcntl.flock(instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error(f'ROS Domain {domain} 已有实时 YOLO 进程')

        import torch
        from ultralytics import YOLO

        torch.set_num_threads(2)
        if args.device != 'cpu' and not torch.cuda.is_available():
            parser.error('CUDA 不可用，请检查设备权限或指定 --device cpu')
        model = YOLO(str(args.weights.resolve()), task='detect')
        print(f'加载权重 {args.weights}，推理上限 {args.max_fps:g} FPS', flush=True)
        run(model, args)


if __name__ == '__main__':
    main()
