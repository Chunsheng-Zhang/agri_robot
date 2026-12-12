"""On-demand previews and timestamp pairing for the Astra RGB-D camera."""

from collections import deque
from io import BytesIO
import os
from threading import Lock, Thread
from time import monotonic

import numpy as np
from matplotlib import colormaps
from PIL import Image, ImageDraw

from agri_backend.yolo_preview import YoloPreview
from agri_vision.rgbd import (
    FRAME_TIMEOUT_SECONDS, YOLO_IMAGE_TOPIC, color_pixels, depth_intrinsics, depth_pixels, frame_from_image, pick_pair,
)

NEAR_MM, FAR_MM = 500, 2000
FRAME_COUNT, MIN_VALID = 10, 8
RGB_PREVIEW_SIZE = (640, 480)
RGB_JPEG_QUALITY = 85
DEPTH_PREVIEW_WIDTH, DEPTH_PREVIEW_HEIGHT = 320, 240
DEPTH_JPEG_QUALITY = 40
PREVIEW_LEASE_SECONDS = 4.0
TURBO = np.rint(colormaps['turbo'](np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8)


def nearest_patch(frames, intrinsics, columns, rows):
    """Find the nearest coherent surface in the recent depth window, in metres."""
    samples = np.stack(frames)
    count = (samples > 0).sum(axis=0)
    ordered = np.sort(samples, axis=0)
    start = len(frames) - count
    last = np.maximum(count - 1, 0)

    def ordered_depth(offset):
        index = np.minimum(start + offset, len(frames) - 1)
        return np.take_along_axis(ordered, index[None, ...], axis=0)[0].astype(np.float32)

    depth = (ordered_depth(last // 2) + ordered_depth(count // 2)) / 2
    tolerance = np.maximum(40.0, depth * 0.05)
    stable = (count >= MIN_VALID) & (samples[-1] > 0)
    stable &= (ordered_depth(last * 9 // 10) - ordered_depth(last // 10) <= tolerance)
    stable &= (np.abs(samples[-1] - depth) <= tolerance)

    fx, fy, cx, cy = intrinsics
    distance = depth * np.sqrt(1 + ((columns - cx) / fx) ** 2 + ((rows - cy) / fy) ** 2)
    windows = np.lib.stride_tricks.sliding_window_view(np.where(stable, distance, np.inf), (5, 5))
    high = windows.max(axis=(-1, -2))
    low = windows.min(axis=(-1, -2))
    coherent = np.isfinite(high) & (high <= low + np.maximum(40.0, low * 0.05))
    if not coherent.any():
        return None
    y, x = np.unravel_index(np.argmin(np.where(coherent, high, np.inf)), high.shape)
    return float(np.median(windows[y, x])) / 1000.0, int(x + 2), int(y + 2)


def render_depth(depth, measurement):
    shade = np.clip((depth.astype(np.float32) - NEAR_MM) * (255.0 / (FAR_MM - NEAR_MM)), 0, 255)
    rgb = TURBO[shade.astype(np.uint8)]
    rgb[depth == 0] = 0
    image = Image.fromarray(rgb)
    if measurement is not None:
        _, x, y = measurement
        box = (x - 6, y - 6, x + 6, y + 6)
        draw = ImageDraw.Draw(image)
        draw.ellipse(box, outline='black', width=3)
        draw.ellipse(box, outline='white', width=1)
    return jpeg(image, DEPTH_JPEG_QUALITY)


def jpeg(image, quality, *, optimize=False):
    with BytesIO() as stream:
        image.save(stream, format='JPEG', quality=quality, optimize=optimize)
        return stream.getvalue()


class DepthPreview:
    """Keep bounded queues only while a web client is requesting images."""

    def __init__(self, node):
        self.node = node
        self.yolo = YoloPreview()
        self.lock = Lock()
        self.render_lock = Lock()
        self.frames = deque(maxlen=64)
        self.colors = deque(maxlen=12)
        self.annotated_colors = deque(maxlen=6)
        self.last_request = -float('inf')
        self.last_pair_request = -float('inf')
        self.last_yolo_request = -float('inf')
        self.camera_info = None
        self.subscriptions = ()
        self.color_subscription = None
        self.yolo_subscription = None
        self.cached = None
        self.cached_pair = None
        node.create_timer(0.25, self.update_subscriptions)

    def update_subscriptions(self):
        with self.lock:
            now = monotonic()
            active = now - self.last_request < PREVIEW_LEASE_SECONDS
            wants_color = now - self.last_pair_request < PREVIEW_LEASE_SECONDS
            wants_yolo = now - self.last_yolo_request < PREVIEW_LEASE_SECONDS
            if not active and self.subscriptions:
                for subscription in self.subscriptions:
                    self.node.destroy_subscription(subscription)
                self.subscriptions = ()
                self.frames.clear()
                self.camera_info = None
                self.cached = None
                self.cached_pair = None
            elif active and not self.subscriptions:
                from rclpy.qos import qos_profile_sensor_data
                from sensor_msgs.msg import CameraInfo, Image as RosImage

                depth_topic = '/camera/depth/image_raw'
                self.subscriptions = (
                    self.node.create_subscription(RosImage, depth_topic, self.receive_depth,
                                                  self.image_qos(depth_topic)),
                    self.node.create_subscription(CameraInfo, '/camera/depth/camera_info', self.receive_info,
                                                  qos_profile_sensor_data),
                )
            if not wants_color and self.color_subscription is not None:
                self.node.destroy_subscription(self.color_subscription)
                self.color_subscription = None
                self.colors.clear()
                self.cached_pair = None
            elif wants_color and self.color_subscription is None:
                from sensor_msgs.msg import Image as RosImage

                color_topic = os.getenv('AGRI_CAMERA_TOPIC', '/camera/color/image_raw')
                self.color_subscription = self.node.create_subscription(
                    RosImage, color_topic, self.receive_color, self.image_qos(color_topic))
            if not wants_yolo and self.yolo_subscription is not None:
                self.node.destroy_subscription(self.yolo_subscription)
                self.yolo_subscription = None
                self.annotated_colors.clear()
                self.cached_pair = None
            elif wants_yolo and self.yolo_subscription is None:
                from sensor_msgs.msg import Image as RosImage

                self.yolo_subscription = self.node.create_subscription(
                    RosImage, YOLO_IMAGE_TOPIC, self.receive_annotated, self.image_qos(YOLO_IMAGE_TOPIC))
        self.yolo.update(lambda: self.node.count_publishers(YOLO_IMAGE_TOPIC) > 0)

    def image_qos(self, topic):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

        publishers = self.node.get_publishers_info_by_topic(topic)
        if publishers and all(pub.qos_profile.reliability == ReliabilityPolicy.RELIABLE for pub in publishers):
            return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        return qos_profile_sensor_data

    def receive_info(self, msg):
        info = depth_intrinsics(msg)
        with self.lock:
            self.camera_info = info

    def receive_depth(self, msg):
        pixels = depth_pixels(msg)
        if pixels is not None:
            rows = np.arange(DEPTH_PREVIEW_HEIGHT) * msg.height // DEPTH_PREVIEW_HEIGHT
            columns = np.arange(DEPTH_PREVIEW_WIDTH) * msg.width // DEPTH_PREVIEW_WIDTH
            self.receive(self.frames, msg, pixels[rows[:, None], columns])

    def receive_color(self, msg):
        pixels = color_pixels(msg)
        if pixels is not None:
            self.receive(self.colors, msg, pixels)

    def receive_annotated(self, msg):
        pixels = color_pixels(msg)
        if pixels is not None:
            self.receive(self.annotated_colors, msg, pixels)

    def receive(self, queue, msg, pixels):
        frame = frame_from_image(msg, pixels, monotonic())
        with self.lock:
            if queue and (queue[-1].layout != frame.layout or (
                    frame.stamp_ns and queue[-1].stamp_ns > frame.stamp_ns + 1_000_000_000)):
                queue.clear()
                self.cached = None
                self.cached_pair = None
            queue.append(frame)

    def render(self, depth, history, info):
        # Keep the existing roughly one-second stability window at full capture rate.
        frames = []
        cutoff = depth.received
        for frame in reversed(history):
            if depth.received - frame.received > 1.4:
                break
            if frame.received > cutoff or (depth.stamp_ns > 0 and frame.stamp_ns > depth.stamp_ns):
                continue
            frames.append(frame.pixels)
            cutoff = frame.received - 0.075
            if len(frames) == FRAME_COUNT:
                break
        measurement = None
        status = 'stabilizing'
        if len(frames) == FRAME_COUNT:
            status = 'uncalibrated'
            if info is not None and info[0] == depth.layout:
                width, height, _ = depth.layout
                rows = (np.arange(DEPTH_PREVIEW_HEIGHT) * height // DEPTH_PREVIEW_HEIGHT)[:, None]
                columns = np.arange(DEPTH_PREVIEW_WIDTH) * width // DEPTH_PREVIEW_WIDTH
                measurement = nearest_patch(frames[::-1], info[1], columns, rows)
                status = 'ready' if measurement else 'no-stable-depth'
        return render_depth(depth.pixels, measurement), status, measurement[0] if measurement else None

    def snapshot(self):
        with self.render_lock:
            now = monotonic()
            with self.lock:
                self.last_request = now
                if not self.frames or now - self.frames[-1].received > FRAME_TIMEOUT_SECONDS:
                    return None, 'waiting', None
                if self.cached is not None and now - self.cached[0] < 0.35:
                    return self.cached[1]
                history = tuple(self.frames)
                depth = history[-1]
                info = self.camera_info
            result = self.render(depth, history, info)
            with self.lock:
                if self.frames and self.frames[-1].layout == depth.layout:
                    self.cached = now, result
            return result

    def paired_snapshot(self, mode='raw'):
        with self.render_lock:
            now = monotonic()
            with self.lock:
                self.last_request = self.last_pair_request = now
                colors = tuple(self.colors)
                annotated = ()
                if mode == 'yolo':
                    self.last_yolo_request = now
                    annotated = tuple(self.annotated_colors)
                history = tuple(self.frames)
                info = self.camera_info
            source = 'raw'
            if mode == 'yolo':
                color, depth, status = pick_pair(annotated, history, now)
                source = 'yolo' if color is not None else 'yolo-waiting'
            if source != 'yolo':
                color, depth, status = pick_pair(colors, history, now)
            if color is None:
                return None, None, status, None, source
            key = color, depth, status, info, source
            if self.cached_pair is not None and self.cached_pair[0] == key:
                return self.cached_pair[1]
            depth_jpeg, distance = None, None
            if depth is not None:
                depth_jpeg, status, distance = self.render(depth, history, info)
            color_image = Image.fromarray(color.pixels)
            color_image.thumbnail(RGB_PREVIEW_SIZE, Image.Resampling.LANCZOS)
            result = jpeg(color_image, RGB_JPEG_QUALITY, optimize=True), depth_jpeg, status, distance, source
            self.cached_pair = key, result
            return result


class CameraPreviewWorker:
    """Deserialize image messages separately from the robot status/control executor."""

    def __init__(self):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        self.node = Node('agri_camera_preview', enable_rosout=False, start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        try:
            self.preview = DepthPreview(self.node)
            self.executor.add_node(self.node)
            self.thread = Thread(target=self.executor.spin, daemon=True, name='ros2_camera_preview')
            self.thread.start()
        except Exception:
            self.executor.shutdown()
            self.node.destroy_node()
            raise

    def close(self):
        try:
            self.preview.yolo.close()
        finally:
            self.executor.shutdown()
            self.thread.join(timeout=2)
            self.node.destroy_node()
