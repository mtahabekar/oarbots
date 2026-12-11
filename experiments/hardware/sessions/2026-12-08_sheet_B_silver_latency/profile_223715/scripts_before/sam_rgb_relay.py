#!/usr/bin/env python3
"""Camera-local, timestamp-preserving JPEG relay for the SAM shadow test; no command publishers."""
import argparse
import json
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

NAMESPACES = {'overhead': '/nuc', 'blue_wrist': '/oarbot_blue/azure_kinect',
              'silver_wrist': '/oarbot_silver/azure_kinect'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', choices=NAMESPACES, required=True)
    parser.add_argument('--seconds', type=float, default=600)
    parser.add_argument('--rate', type=float, default=15)
    args = parser.parse_args()
    if not 0 < args.rate <= 15 or not 0 < args.seconds <= 1800:
        parser.error('Expected 0 < rate <= 15 and 0 < seconds <= 1800')
    rclpy.init()
    node = Node('sam_rgb_relay')
    cv2.setNumThreads(1)
    sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    bridge = CvBridge()
    pub = node.create_publisher(CompressedImage, f'/fabric/sam_shadow/{args.camera}/rgb/compressed', sensor)
    counts = dict(frames=0, stale=0, bytes=0)
    last = [-1, -1]

    def frame(message):
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds-stamp)/1e9
        bucket = int(stamp/1e9*args.rate)
        if stamp <= last[0] or bucket == last[1]:
            return
        if not 0 <= age <= .25:
            counts['stale'] += 1
            return
        bgr = bridge.imgmsg_to_cv2(message, 'bgr8')
        ok, data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError('JPEG encoding failed')
        pub.publish(CompressedImage(header=message.header, format='jpeg', data=data.tobytes()))
        counts['frames'] += 1
        counts['bytes'] += len(data)
        last[:] = stamp, bucket

    sub = node.create_subscription(Image, NAMESPACES[args.camera]+'/rgb/image_raw', frame, sensor)
    end = time.monotonic()+args.seconds
    print(f'{args.camera}: JPEG relay at up to {args.rate:g} Hz for {args.seconds:g} s', flush=True)
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(json.dumps(counts), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
