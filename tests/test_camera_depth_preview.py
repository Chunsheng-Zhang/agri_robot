from io import BytesIO
import signal
from types import SimpleNamespace

import numpy as np
from fastapi import FastAPI
from fastapi.testclient import TestClient
from PIL import Image

from agri_backend import camera_depth, yolo_preview
from agri_backend.devices import install_routes
from agri_vision.rgbd import Frame, pick_pair


def test_nearest_patch_ignores_holes_speckles_and_unstable_pixels():
    frames = []
    for index in range(10):
        frame = np.full((40, 60), 1200, dtype=np.uint16)
        frame[:10, :] = 0
        frame[11, 20] = 250
        frame[12:20, 22:30] = 550 if index % 2 else 700
        frame[25:33, 26:34] = 820 + index % 2
        frames.append(frame)

    rows, columns = np.ogrid[:40, :60]
    measurement = camera_depth.nearest_patch(frames, (60, 60, 29.5, 29.5), columns, rows)
    distance, x, y = measurement
    assert 0.819 < distance < 0.825
    assert 26 <= x < 34 and 25 <= y < 33

    frames[-1][25:33, 26:34] = 0
    assert camera_depth.nearest_patch(frames, (60, 60, 29.5, 29.5), columns, rows)[0] > 1.19


def test_depth_preview_respects_stride_endian_and_discards_expired_distance(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(camera_depth, 'monotonic', lambda: clock[0])
    node = SimpleNamespace(create_timer=lambda *_: None)
    preview = camera_depth.DepthPreview(node)
    assert preview.snapshot() == (None, 'waiting', None)

    width, height = 640, 480
    frame = np.full((height, width + 2), 810, dtype='>u2')
    frame[:, width:] = 0
    header = SimpleNamespace(frame_id='depth_optical')
    preview.receive_info(SimpleNamespace(k=(570, 0, 320, 0, 570, 240, 0, 0, 1),
                                         width=width, height=height, header=header))
    msg = SimpleNamespace(data=frame.tobytes(), step=frame.strides[0], is_bigendian=True,
                          width=width, height=height, encoding='16UC1', header=header)
    for index in range(10):
        clock[0] = index * 0.1
        preview.receive_depth(msg)
    image, status, distance = preview.snapshot()
    assert Image.open(BytesIO(image)).size == (320, 240)
    assert status == 'ready'
    assert 0.810 <= distance < 0.812
    clock[0] += 0.8
    assert preview.snapshot() == (None, 'waiting', None)


def test_depth_http_headers_pair_distance_with_jpeg_and_never_cache_it():
    app = FastAPI()
    install_routes(app, lambda: None)
    client = TestClient(app)
    url = '/api/camera/depth-preview'
    unavailable = client.get(url)
    assert unavailable.status_code == 204
    assert 'X-Depth-Distance-M' not in unavailable.headers

    preview = SimpleNamespace(snapshot=lambda: (b'\xff\xd8sample', 'ready', 0.8234))
    app.state.ros_bridge = SimpleNamespace(started=True, node=SimpleNamespace(depth_preview=preview))
    response = client.get(url)
    assert response.headers['content-type'] == 'image/jpeg'
    assert response.headers['cache-control'] == 'no-store'
    assert response.headers['X-Depth-Status'] == 'ready'
    assert response.headers['X-Depth-Distance-M'] == '0.823'


def test_pair_prefers_nearest_depth_and_rejects_wrong_coordinates_or_stale_pairs():
    def frame(receipt, milliseconds, optical_frame='camera_color_optical_frame'):
        return Frame(receipt, milliseconds * 1_000_000, (640, 480, optical_frame), None)

    old_rgb, new_rgb = frame(1.0, 1000), frame(1.05, 1050)
    old_depth, good_depth = frame(0.97, 978), frame(1.01, 1009)
    colors, depths = [old_rgb, new_rgb], [old_depth, good_depth]
    assert pick_pair(colors, depths, 1.06) == (old_rgb, good_depth, 'paired')

    new_depth = frame(1.05, 1040)
    assert pick_pair(colors, [*depths, new_depth], 1.06) == (new_rgb, new_depth, 'paired')
    assert pick_pair([new_rgb], [good_depth], 1.06) == (new_rgb, None, 'unmatched')
    assert pick_pair([new_rgb], [frame(1.05, 1050, 'unregistered')], 1.06) == (
        new_rgb, None, 'unaligned')
    assert pick_pair([frame(1.72, 1720)], depths, 1.73)[2] == 'waiting-depth'
    assert pick_pair(colors, depths, 1.8) == (None, None, 'waiting')


def test_rgbd_response_has_two_jpegs_and_clears_range_when_no_depth():
    app = FastAPI()
    install_routes(app, lambda: None)
    client = TestClient(app)
    color, depth = b'\xff\xd8color', b'\xff\xd8depth'
    preview = SimpleNamespace(paired_snapshot=lambda mode: (color, depth, 'ready', 0.823, mode))
    app.state.ros_bridge = SimpleNamespace(started=True, node=SimpleNamespace(depth_preview=preview))
    url = '/api/camera/rgbd-preview'
    response = client.get(url)
    assert response.status_code == 200
    assert response.headers['Content-Type'] == 'application/octet-stream'
    assert response.content == color + depth
    assert int(response.headers['X-RGB-Bytes']) == len(color)
    assert response.headers['X-RGB-Source'] == 'raw'
    assert response.headers['X-Depth-Distance-M'] == '0.823'
    assert not any('stamp' in key or 'delta' in key for key in response.headers)
    assert client.get(url, params={'mode': 'yolo'}).headers['X-RGB-Source'] == 'yolo'
    preview.paired_snapshot = lambda mode: (color, None, 'unmatched', None, 'yolo-waiting')
    response = client.get(url, params={'mode': 'yolo'})
    assert response.content == color
    assert response.headers['X-RGB-Source'] == 'yolo-waiting'
    assert response.headers['X-Depth-Status'] == 'unmatched'
    assert 'X-Depth-Distance-M' not in response.headers


def test_selected_yolo_frame_pairs_by_rgb_stamp_and_falls_back_when_stale(monkeypatch):
    clock = [1.25]
    monkeypatch.setattr(camera_depth, 'monotonic', lambda: clock[0])
    preview = camera_depth.DepthPreview(SimpleNamespace(create_timer=lambda *_: None))

    def frame(received, stamp, value, dtype):
        shape = (240, 320, 3) if dtype == np.uint8 else (240, 320)
        return Frame(received, stamp * 1_000_000, (640, 480, 'rgb_optical'), np.full(shape, value, dtype=dtype))

    preview.colors.append(frame(1.2, 1200, 45, np.uint8))
    preview.annotated_colors.append(frame(1.24, 1100, 190, np.uint8))
    old_depth = frame(1.10, 1100, 800, np.uint16)
    new_depth = frame(1.20, 1200, 1400, np.uint16)
    preview.frames.extend((old_depth, new_depth))

    # Check the actual frame provided to the existing depth renderer.
    monkeypatch.setattr(preview, 'render', lambda depth, *_: (depth, 'ready', None))
    for view, intensity, expected_depth in [('raw', 45, new_depth), ('yolo', 190, old_depth)]:
        jpeg, depth, status, _, source = preview.paired_snapshot(view)
        assert all(abs(channel - intensity) <= 2 for channel in Image.open(BytesIO(jpeg)).getpixel((0, 0)))
        assert depth is expected_depth
        assert (status, source) == ('ready', view)

    preview.annotated_colors.clear()
    preview.annotated_colors.append(frame(0.5, 500, 190, np.uint8))
    jpeg, depth, status, _, source = preview.paired_snapshot('yolo')
    assert all(abs(channel - 45) <= 2 for channel in Image.open(BytesIO(jpeg)).getpixel((0, 0)))
    assert depth is new_depth
    assert (status, source) == ('ready', 'yolo-waiting')

    preview.annotated_colors.append(frame(1.25, 1150, 190, np.uint8))
    jpeg, depth, status, distance, source = preview.paired_snapshot('yolo')
    assert jpeg and depth is None and distance is None
    assert (status, source) == ('unmatched', 'yolo')


def test_raw_and_annotated_preview_preserve_native_rgb_detail():
    preview = camera_depth.DepthPreview(SimpleNamespace(create_timer=lambda *_: None))
    header = SimpleNamespace(frame_id='rgb_optical', stamp=SimpleNamespace(sec=1, nanosec=0))
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    color[:, ::2] = 255
    depth = np.full((480, 640), 800, dtype='<u2')
    preview.receive_color(SimpleNamespace(width=640, height=480, step=640 * 3, encoding='rgb8',
                                          header=header, data=color.tobytes()))
    preview.receive_annotated(SimpleNamespace(width=640, height=480, step=640 * 3, encoding='bgr8',
                                              header=header, data=color.tobytes()))
    preview.receive_depth(SimpleNamespace(width=640, height=480, step=640 * 2, encoding='16UC1',
                                          header=header, data=depth.tobytes(), is_bigendian=False))

    for mode in ('raw', 'yolo'):
        rgb_bytes, depth_bytes, _, _, source = preview.paired_snapshot(mode)
        assert source == mode
        rgb = Image.open(BytesIO(rgb_bytes))
        assert rgb.size == (640, 480)
        assert rgb.getpixel((40, 40))[0] - rgb.getpixel((41, 40))[0] > 180
        assert Image.open(BytesIO(depth_bytes)).size == (320, 240)


def test_yolo_preview_leases_share_one_process_and_released_leases_cannot_renew(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(yolo_preview, 'monotonic', lambda: clock[0])
    app = FastAPI()
    install_routes(app, lambda: None)
    client = TestClient(app)
    manager = yolo_preview.YoloPreview()
    preview = SimpleNamespace(yolo=manager, paired_snapshot=lambda mode: (b'rgb', b'depth', 'ready', None, mode))
    app.state.ros_bridge = SimpleNamespace(started=True, node=SimpleNamespace(depth_preview=preview))
    starts, signals = [], []

    def start_process():
        child = SimpleNamespace(pid=123, returncode=None)
        child.poll = lambda: child.returncode
        starts.append(child)
        return child

    monkeypatch.setattr(manager, 'start_process', start_process)
    monkeypatch.setattr(yolo_preview.os, 'killpg', lambda pid, sig: signals.append((pid, sig)))
    manager.update(lambda: False)
    assert not starts

    path = '/api/camera/yolo-preview'
    first = client.post(path).json()['lease']
    second = client.post(path).json()['lease']
    manager.update(lambda: False)
    url = '/api/camera/rgbd-preview'
    reply = client.get(url, params={'mode': 'yolo', 'lease': second})
    assert reply.headers['X-YOLO-Status'] == 'ready'
    assert client.delete(f'{path}/{first}').status_code == 204
    assert client.get(url, params={'mode': 'yolo', 'lease': first}).status_code == 409
    manager.update(lambda: False)
    assert len(starts) == 1 and not signals

    clock[0] += yolo_preview.LEASE_SECONDS
    manager.update(lambda: False)
    assert signals == [(123, signal.SIGINT)]
    assert client.get(url, params={'mode': 'yolo', 'lease': second}).status_code == 409
    clock[0] += yolo_preview.STOP_SECONDS
    manager.update(lambda: False)
    assert signals[-1] == (123, signal.SIGKILL)
    starts[0].returncode = -signal.SIGKILL
    manager.update(lambda: False)
    assert manager.process is None


def test_yolo_preview_leaves_external_publisher_running_and_backs_off_failed_start(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(yolo_preview, 'monotonic', lambda: clock[0])
    preview = yolo_preview.YoloPreview()
    lease = preview.acquire()
    starts = []

    def start_process():
        starts.append(clock[0])
        return SimpleNamespace(returncode=1, poll=lambda: 1)

    monkeypatch.setattr(preview, 'start_process', start_process)
    preview.update(lambda: True)
    assert not starts
    preview.update(lambda: False)
    preview.update(lambda: False)
    assert preview.status() == 'error'
    assert len(starts) == 1
    clock[0] += 4
    assert preview.renew(lease)
    clock[0] += 4
    preview.update(lambda: False)
    assert len(starts) == 2
