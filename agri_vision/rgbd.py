"""Shared frame decoding and timestamp pairing for the web and YOLO RGB-D consumers."""

from dataclasses import dataclass
from math import isfinite

import numpy as np


PAIR_TOLERANCE_NS = 20_000_000
PAIR_SEARCH_SECONDS = 0.15
FRAME_TIMEOUT_SECONDS = 0.7
YOLO_IMAGE_TOPIC = '/agri_vision/yolo/image_annotated'


@dataclass(eq=False)
class Frame:
    received: float
    stamp_ns: int
    layout: tuple[int, int, str]
    pixels: np.ndarray


def frame_from_image(message, pixels, received):
    stamp = getattr(message.header, 'stamp', None)
    return Frame(received, stamp.sec * 1_000_000_000 + stamp.nanosec if stamp else 0,
                 (message.width, message.height, message.header.frame_id), pixels)


def valid_layout(message, bytes_per_pixel):
    return (message.width >= 5 and message.height >= 5 and message.step >= message.width * bytes_per_pixel
            and len(message.data) >= message.step * message.height)


def color_pixels(message):
    if message.encoding not in ('rgb8', 'bgr8') or not valid_layout(message, 3):
        return None
    raw = np.ndarray((message.height, message.width, 3), dtype=np.uint8,
                     buffer=message.data, strides=(message.step, 3, 1))
    return raw[:, :, ::-1] if message.encoding == 'bgr8' else raw


def depth_pixels(message):
    if message.encoding != '16UC1' or not valid_layout(message, 2):
        return None
    return np.ndarray((message.height, message.width), dtype='>u2' if message.is_bigendian else '<u2',
                      buffer=message.data, strides=(message.step, 2))


def depth_intrinsics(message):
    fx, fy, cx, cy = message.k[0], message.k[4], message.k[2], message.k[5]
    if fx > 0 and fy > 0 and all(isfinite(value) for value in (fx, fy, cx, cy)):
        return (message.width, message.height, message.header.frame_id), (fx, fy, cx, cy)
    return None


def pick_pair(colors, depths, now):
    """Pick the newest match in RGB coordinates, or return the newest RGB alone."""
    if not colors or now - colors[-1].received > FRAME_TIMEOUT_SECONDS:
        return None, None, 'waiting'
    color = colors[-1]
    if not depths or now - depths[-1].received > FRAME_TIMEOUT_SECONDS:
        return color, None, 'waiting-depth'
    if not color.layout[2] or color.layout != depths[-1].layout:
        return color, None, 'unaligned'
    candidates = [depth for depth in depths
                  if depth.stamp_ns > 0 and depth.layout == color.layout
                  and now - depth.received <= FRAME_TIMEOUT_SECONDS]
    for rgb in reversed(colors):
        if color.received - rgb.received > PAIR_SEARCH_SECONDS or now - rgb.received > FRAME_TIMEOUT_SECONDS:
            break
        if rgb.stamp_ns <= 0 or rgb.layout != color.layout or not candidates:
            continue
        depth = min(candidates, key=lambda item: abs(item.stamp_ns - rgb.stamp_ns))
        if abs(depth.stamp_ns - rgb.stamp_ns) <= PAIR_TOLERANCE_NS:
            return rgb, depth, 'paired'
    return color, None, 'unmatched'
