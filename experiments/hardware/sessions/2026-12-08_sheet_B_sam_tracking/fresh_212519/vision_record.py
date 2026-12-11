#!/usr/bin/env python3
"""Record timestamped RGB-D on a camera host for offline vision tests; publishes no commands.

    vision_record.py --camera overhead --out /dev/shm/vision --start-at UNIX_SECONDS --seconds 30 --rate 5
RGB JPEG names are numeric for the official SAM 2 video loader. Registered depth, capture-time root poses,
CameraInfo, source stamps and capture/publication ages are saved separately.
"""
import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


NAMESPACES = {'overhead': '/nuc', 'blue_wrist': '/oarbot_blue/azure_kinect',
              'silver_wrist': '/oarbot_silver/azure_kinect'}


def stamp_ns(header):
    return header.stamp.sec*1_000_000_000 + header.stamp.nanosec


def matrix(transform):
    q, p = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    result = np.eye(4)
    result[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    result[:3, 3] = [p.x, p.y, p.z]
    return result.tolist()


class Recorder(Node):
    def __init__(self, args):
        super().__init__('vision_record')
        self.args, self.info, self.last_bucket, self.last_stamp = args, None, None, -1
        self.frames, self.errors, self.stale = 0, 0, 0
        self.bridge, self.tf = CvBridge(), Buffer()
        self.listener = TransformListener(self.tf, self)
        self.root = ('nuc/camera_base' if args.camera == 'overhead'
                     else f'oarbot_{args.camera.split("_")[0]}/base_link')
        for name in ('rgb', 'depth'):
            (args.out / name).mkdir(parents=True)
        self.log = (args.out / 'frames.jsonl').open('w', buffering=1)
        namespace = NAMESPACES[args.camera]
        self.create_subscription(CameraInfo, namespace + '/rgb/camera_info', self.on_info, SENSOR)
        self.sync = ApproximateTimeSynchronizer([
            Subscriber(self, Image, namespace + '/rgb/image_raw', qos_profile=SENSOR),
            Subscriber(self, Image, namespace + '/depth_to_rgb/image_raw', qos_profile=SENSOR)], 5, .015)
        self.sync.registerCallback(self.on_images)

    def on_info(self, msg):
        self.info = msg

    def on_images(self, rgb, depth_msg):
        now = time.time()
        if self.info is None or not self.args.start_at <= now < self.args.start_at + self.args.seconds:
            return
        stamp = stamp_ns(rgb.header)
        bucket = int(stamp/1e9*self.args.rate)
        if stamp <= self.last_stamp or bucket == self.last_bucket:
            return
        age_ms = (self.get_clock().now().nanoseconds-stamp)/1e6
        if not 0 <= age_ms <= 250:
            self.stale += 1
            return
        if (rgb.header.frame_id != self.info.header.frame_id or depth_msg.header.frame_id != rgb.header.frame_id
                or (rgb.width, rgb.height) != (self.info.width, self.info.height)
                or (depth_msg.width, depth_msg.height) != (rgb.width, rgb.height)
                or depth_msg.encoding != '16UC1'):
            self.errors += 1
            return
        started = time.monotonic()
        bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        index = self.frames
        if not cv2.imwrite(str(self.args.out / 'rgb' / f'{index:06d}.jpg'), bgr,
                           [cv2.IMWRITE_JPEG_QUALITY, 92]):
            raise RuntimeError('Could not save RGB image')
        if not cv2.imwrite(str(self.args.out / 'depth' / f'{index:06d}.png'), depth):
            raise RuntimeError('Could not save registered depth')
        if not self.frames:
            (self.args.out / 'camera_info.json').write_text(json.dumps(dict(
                width=self.info.width, height=self.info.height, k=list(self.info.k), d=list(self.info.d),
                distortion_model=self.info.distortion_model, frame_id=self.info.header.frame_id), indent=2))
        record = dict(index=index, stamp_ns=stamp, relative_sec=stamp/1e9-self.args.start_at,
                      receive_age_ms=round(age_ms, 3),
                      rgbd_skew_ms=(stamp_ns(depth_msg.header)-stamp)/1e6, frame_id=rgb.header.frame_id,
                      root=self.root)
        try:
            record['T_root_rgb'] = matrix(self.tf.lookup_transform(
                self.root, rgb.header.frame_id, Time.from_msg(rgb.header.stamp)).transform)
        except TransformException as exc:
            record['pose_error'] = str(exc)
        record['write_ms'] = round(1000*(time.monotonic()-started), 2)
        self.log.write(json.dumps(record) + '\n')
        self.frames += 1
        self.last_stamp, self.last_bucket = stamp, bucket


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', choices=NAMESPACES, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--start-at', type=float, default=0)
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--rate', type=float, default=5)
    args = parser.parse_args()
    if not np.isfinite([args.start_at, args.seconds, args.rate]).all() or not 0 < args.rate <= 15 or args.seconds <= 0:
        parser.error('Expected finite times, positive duration and 0 < rate <= 15')
    if args.start_at <= 0:
        args.start_at = time.time()+3
    if args.start_at+args.seconds <= time.time():
        parser.error('Capture deadline is already past')
    rclpy.init()
    node = Recorder(args)
    print(f'{args.camera}: waiting until {args.start_at:.3f}; {args.seconds:g} s at {args.rate:g} Hz', flush=True)
    try:
        while rclpy.ok() and time.time() < args.start_at+args.seconds:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        summary = dict(camera=args.camera, frames=node.frames, geometry_errors=node.errors, stale_pairs=node.stale,
                       start_at=args.start_at, seconds=args.seconds, rate=args.rate)
        (args.out / 'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        print(json.dumps(summary), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.frames else 1


if __name__ == '__main__':
    raise SystemExit(main())
