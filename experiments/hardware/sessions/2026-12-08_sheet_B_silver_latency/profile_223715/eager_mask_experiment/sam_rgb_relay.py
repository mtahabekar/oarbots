#!/usr/bin/env python3
"""Camera-local, timestamp-preserving JPEG relay for the SAM shadow test; no command publishers."""
import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
import yaml

NAMESPACES = {'overhead': '/nuc', 'blue_wrist': '/oarbot_blue/azure_kinect',
              'silver_wrist': '/oarbot_silver/azure_kinect'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', choices=NAMESPACES, required=True)
    parser.add_argument('--seconds', type=float, default=600)
    parser.add_argument('--rate', type=float, default=15)
    parser.add_argument('--out', type=Path, help='Optional per-frame timing JSONL')
    parser.add_argument('--cell-dir',type=Path,help='Publish a lossless raw-HSV glove mask using this cell profile')
    args = parser.parse_args()
    if not 0 < args.rate <= 15 or not 0 < args.seconds <= 1800:
        parser.error('Expected 0 < rate <= 15 and 0 < seconds <= 1800')
    rclpy.init()
    node = Node('sam_rgb_relay_'+args.camera)
    cv2.setNumThreads(1)
    sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    bridge = CvBridge()
    pub = node.create_publisher(CompressedImage, f'/fabric/sam_shadow/{args.camera}/rgb/compressed', sensor)
    glove_pub = None
    if args.cell_dir:
        settings=yaml.safe_load((args.cell_dir/f'perception_{args.camera}.yaml').read_text())['/**']['ros__parameters']
        overlay=yaml.safe_load((args.cell_dir/'perception_workspace.yaml').read_text())
        settings.update(overlay.get(NAMESPACES[args.camera]+'/fabric_perception',{}).get('ros__parameters',{}))
        glove_lower,glove_upper=tuple(settings['glove_hsv_lower']),tuple(settings['glove_hsv_upper'])
        glove_pub=node.create_publisher(CompressedImage,f'/fabric/sam_shadow/{args.camera}/glove_mask/compressed',sensor)
    counts = dict(frames=0, stale=0, bytes=0)
    last = [-1, -1]
    log = None
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        log = args.out.open('w', buffering=1)

    def frame(message):
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds-stamp)/1e9
        begin = time.perf_counter()
        bucket = int(stamp/1e9*args.rate)
        if stamp <= last[0] or bucket == last[1]:
            return
        if not 0 <= age <= .25:
            counts['stale'] += 1
            return
        bgr = bridge.imgmsg_to_cv2(message, 'bgr8')
        converted = time.perf_counter()
        ok, data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError('JPEG encoding failed')
        pub.publish(CompressedImage(header=message.header, format='jpeg', data=data.tobytes()))
        published = time.perf_counter()
        rgb_age=(node.get_clock().now().nanoseconds-stamp)/1e6
        glove_ms=0.
        if glove_pub is not None:
            # Same raw-pixel HSV exclusion as the observation adapter, before JPEG compression.
            hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
            glove=cv2.inRange(hsv,glove_lower,glove_upper)
            glove_ok,glove_png=cv2.imencode('.png',glove,[cv2.IMWRITE_PNG_COMPRESSION,1])
            if not glove_ok:raise RuntimeError('Glove PNG encoding failed')
            glove_pub.publish(CompressedImage(header=message.header,format='png',data=glove_png.tobytes()))
            glove_ms=1000*(time.perf_counter()-published)
        if log:
            log.write(json.dumps(dict(stamp_ns=stamp, arrival_age_ms=age*1000,
                convert_ms=1000*(converted-begin), encode_publish_ms=1000*(published-converted),
                publication_age_ms=rgb_age,glove_mask_ms=glove_ms,jpeg_bytes=len(data)))+'\n')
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
        if log:
            log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
