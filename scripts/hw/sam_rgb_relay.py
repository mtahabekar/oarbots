#!/usr/bin/env python3
"""Camera-local, timestamp-preserving JPEG relay for the SAM shadow test; no command publishers."""
import argparse
from collections import OrderedDict
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header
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
    if not 0 < args.rate <= 15 or not 0 < args.seconds <= 7200:
        parser.error('Expected 0 < rate <= 15 and 0 < seconds <= 7200 (real runs: scripts/hw/sam_run.sh)')
    rclpy.init()
    node = Node('sam_rgb_relay_'+args.camera)
    cv2.setNumThreads(1)
    sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    bridge = CvBridge()
    pub = node.create_publisher(CompressedImage, f'/fabric/sam_shadow/{args.camera}/rgb/compressed', sensor)
    glove_pub = None
    cached=OrderedDict()
    if args.cell_dir:
        settings=yaml.safe_load((args.cell_dir/f'perception_{args.camera}.yaml').read_text())['/**']['ros__parameters']
        overlay=yaml.safe_load((args.cell_dir/'perception_workspace.yaml').read_text())
        settings.update(overlay.get(NAMESPACES[args.camera]+'/fabric_perception',{}).get('ros__parameters',{}))
        glove_lower,glove_upper=tuple(settings['glove_hsv_lower']),tuple(settings['glove_hsv_upper'])
        glove_pub=node.create_publisher(CompressedImage,f'/fabric/sam_shadow/{args.camera}/glove_mask/compressed',sensor)
    counts = dict(frames=0, stale=0, bytes=0,glove_masks=0,glove_cache_misses=0)
    last = [-1, -1]
    log = None
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        log = args.out.open('w', buffering=1)
    def requested(header):
        stamp=header.stamp.sec*1_000_000_000+header.stamp.nanosec
        saved=cached.get(stamp)
        if saved is None or saved[0].frame_id!=header.frame_id:
            counts['glove_cache_misses']+=1
            return
        begin=time.perf_counter();original,bgr=saved
        glove=cv2.inRange(cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV),glove_lower,glove_upper)
        ok,png=cv2.imencode('.png',glove,[cv2.IMWRITE_PNG_COMPRESSION,1])
        if not ok:raise RuntimeError('Glove PNG encoding failed')
        glove_pub.publish(CompressedImage(header=original,format='png',data=png.tobytes()))
        counts['glove_masks']+=1
        if log:log.write(json.dumps(dict(kind='requested_glove',stamp_ns=stamp,
            glove_mask_ms=1000*(time.perf_counter()-begin),
            publication_age_ms=(node.get_clock().now().nanoseconds-stamp)/1e6))+'\n')
    if glove_pub is not None:
        request_sub=node.create_subscription(Header,f'/fabric/sam_shadow/{args.camera}/requested_capture',requested,10)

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
        if glove_pub is not None:
            cached[stamp]=(message.header,bgr)
            while len(cached)>8:cached.popitem(last=False)
        converted = time.perf_counter()
        ok, data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError('JPEG encoding failed')
        pub.publish(CompressedImage(header=message.header, format='jpeg', data=data.tobytes()))
        published = time.perf_counter()
        rgb_age=(node.get_clock().now().nanoseconds-stamp)/1e6
        if log:
            log.write(json.dumps(dict(kind='rgb',stamp_ns=stamp, arrival_age_ms=age*1000,
                convert_ms=1000*(converted-begin), encode_publish_ms=1000*(published-converted),
                publication_age_ms=rgb_age,jpeg_bytes=len(data)))+'\n')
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
