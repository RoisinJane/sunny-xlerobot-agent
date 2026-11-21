"""On-demand local YOLO + aligned depth; never connects to motor hardware."""
import argparse
from collections import deque
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
import yaml

from xlerobot_interfaces.srv import LocateObject
from .model import SafetyError


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def image_array(message):
    formats = {'bgr8': (np.uint8, 3), 'rgb8': (np.uint8, 3),
               '16UC1': (np.uint16, 1), '32FC1': (np.float32, 1)}
    if message.encoding not in formats:
        raise SafetyError(f'Unsupported image encoding {message.encoding}')
    dtype, channels = formats[message.encoding]
    dtype = np.dtype(dtype).newbyteorder('>' if message.is_bigendian else '<')
    row_bytes = message.width * channels * dtype.itemsize
    if message.height <= 0 or message.width <= 0 or message.step < row_bytes:
        raise SafetyError('Invalid image dimensions or row stride')
    if len(message.data) != message.step * message.height:
        raise SafetyError('Image buffer length mismatch')
    rows = np.frombuffer(bytes(message.data), np.uint8).reshape(message.height, message.step)
    result = rows[:, :row_bytes].copy().view(dtype).reshape(message.height, message.width, channels)
    return result[:, :, 0] if channels == 1 else result


def depth_point(depth, info, box, min_depth, max_depth):
    if (depth.shape != (info.height, info.width) or not info.header.frame_id
            or not all(math.isfinite(float(v)) for v in info.k) or info.k[0] <= 0 or info.k[4] <= 0):
        raise SafetyError('Aligned depth and valid color CameraInfo must have matching dimensions')
    x1, y1, x2, y2 = (float(value) for value in box)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)) or x2 <= x1 or y2 <= y1:
        raise SafetyError('Invalid detected bounding box')
    if not (0 <= x1 < x2 <= info.width and 0 <= y1 < y2 <= info.height):
        raise SafetyError('Detected box outside image')
    if not all(math.isfinite(float(v)) for v in info.d):
        raise SafetyError('Nonfinite camera distortion')
    # Inner region avoids much of the background outside the object silhouette.
    cx, cy = (x1+x2)/2, (y1+y2)/2
    rx, ry = max(1., (x2-x1)*.15), max(1., (y2-y1)*.15)
    xa, xb = max(0, int(cx-rx)), min(info.width, int(cx+rx)+1)
    ya, yb = max(0, int(cy-ry)), min(info.height, int(cy+ry)+1)
    patch = depth[ya:yb, xa:xb]
    valid = patch[np.isfinite(patch) & (patch >= min_depth) & (patch <= max_depth)]
    if patch.size < 9 or valid.size < max(9, patch.size*.6):
        raise SafetyError('Insufficient valid object depth')
    z = float(np.median(valid))
    if float(np.percentile(valid, 90)-np.percentile(valid, 10)) > .10:
        raise SafetyError('Ambiguous foreground/background depth')
    # Use calibrated distortion coefficients instead of assuming raw RGB is rectified.
    pixels = np.array([[[cx, cy]]], dtype=np.float64)
    if info.distortion_model not in ('plumb_bob', 'rational_polynomial', ''):
        raise SafetyError('Unsupported camera distortion model')
    ray = cv2.undistortPoints(pixels, np.array(info.k).reshape(3, 3),
                              np.array(info.d) if info.d else None)[0, 0]
    return float(ray[0])*z, float(ray[1])*z, z


class PerceptionNode(Node):
    def __init__(self, config, *, detector=None):
        super().__init__('xlerobot_perception')
        self.config = config
        if config['aligned_depth'] is not True:
            raise SafetyError('Color-aligned depth must be enabled in the physical camera driver')
        if detector is None:
            weights = Path(config['weights'])
            if not weights.is_file():
                raise SafetyError(f'Local detector weights missing: {weights}; no automatic download')
            from ultralytics import YOLO
            detector = YOLO(str(weights))
        self.detector = detector
        self.colors, self.depths = deque(maxlen=8), deque(maxlen=8)
        self.info = None
        self.create_subscription(Image, config['color_topic'],
                                 lambda msg: self.colors.append((msg, time.monotonic())), qos_profile_sensor_data)
        self.create_subscription(Image, config['depth_topic'],
                                 lambda msg: self.depths.append((msg, time.monotonic())), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, config['camera_info_topic'], self.on_info, qos_profile_sensor_data)
        self.create_service(LocateObject, '/xlerobot/locate_object', self.locate)

    def on_info(self, message):
        self.info = message

    def locate(self, request, response):
        try:
            if not request.label or not self.colors or not self.depths or self.info is None:
                raise SafetyError('Need object label, current color/depth and CameraInfo')
            color, arrival = self.colors[-1]
            depth, depth_arrival = min(self.depths, key=lambda item:
                abs(stamp_seconds(item[0].header.stamp)-stamp_seconds(color.header.stamp)))
            age = self.config['max_age_sec']
            if time.monotonic()-min(arrival, depth_arrival) > age:
                raise SafetyError('Camera data is stale')
            if abs(stamp_seconds(depth.header.stamp)-stamp_seconds(color.header.stamp)) > self.config['max_sync_error_sec']:
                raise SafetyError('Color/depth are not synchronized')
            if depth.header.frame_id != color.header.frame_id:
                raise SafetyError('Aligned depth must report the color optical frame')
            if color.header.frame_id != self.info.header.frame_id:
                raise SafetyError('CameraInfo frame does not match color frame')
            if (color.width, color.height) != (depth.width, depth.height):
                raise SafetyError('Depth must be aligned to the color image dimensions')
            bgr = image_array(color)
            if color.encoding == 'rgb8':
                bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
            elif color.encoding != 'bgr8':
                raise SafetyError('A color image is required')
            metric = image_array(depth).astype(np.float32)
            if depth.encoding == '16UC1':
                metric *= .001  # REP-118: uint16 depth millimeters.
            elif depth.encoding != '32FC1':
                raise SafetyError('Depth requires 16UC1 millimeters or 32FC1 meters')
            result = self.detector.predict(source=bgr, imgsz=320, conf=self.config['confidence'],
                                           device=self.config['device'], verbose=False)[0]
            matches = [box for box in result.boxes
                       if result.names[int(box.cls.item())] == request.label]
            if len(matches) != 1:
                raise SafetyError(f'Expected exactly one {request.label}; detected {len(matches)}')
            box = matches[0]
            point = depth_point(metric, self.info, box.xyxy[0].tolist(),
                                self.config['min_depth_m'], self.config['max_depth_m'])
            # Inference may be slow; never label an old observation as a new one.
            ros_age = self.get_clock().now().nanoseconds/1e9 - stamp_seconds(color.header.stamp)
            if time.monotonic()-min(arrival, depth_arrival) > age or not 0 <= ros_age <= age:
                raise SafetyError('Observation became stale during inference')
            response.point.header = color.header
            response.point.point.x, response.point.point.y, response.point.point.z = point
            response.confidence = float(box.conf.item())
            response.success = True
            response.message = 'Single object with consistent depth; point is in the color optical frame'
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response


def main(args=None):
    from ament_index_python.packages import get_package_share_directory
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(Path(get_package_share_directory('xlerobot_bridge'))/'config/autonomy.yaml'))
    options = parser.parse_args(args)
    config = yaml.safe_load(Path(options.config).read_text())['perception']
    rclpy.init(args=[])
    node = None
    try:
        node = PerceptionNode(config)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
