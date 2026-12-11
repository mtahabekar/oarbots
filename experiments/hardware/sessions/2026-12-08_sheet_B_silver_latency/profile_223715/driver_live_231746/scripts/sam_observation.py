#!/usr/bin/env python3
"""Camera-local SAM-mask to FabricObservations adapter; isolated topics, no hand/command publishers.

Matches each PNG mask to its exact source RGB capture and synchronized registered depth. Keeps the normal
glove pipeline running. Never fills depth or treats depth support limits as RGB silhouette boundaries.
"""
import argparse
from collections import OrderedDict, Counter
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from geometry_msgs.msg import Point32
from message_filters import Subscriber, ApproximateTimeSynchronizer
from tf2_ros import Buffer, TransformListener, TransformException
import yaml
from fabric_state_msgs.msg import Boundary2D, DepthObservation, FabricObservations
from fabric_perception.core import Camera, depth_metres
from human_hand_tracking.fusion import rotation_matrix
from sam_observation_core import evidence, SparseDepthWorkspace

NAMESPACES = {'overhead': '/nuc', 'blue_wrist': '/oarbot_blue/azure_kinect',
              'silver_wrist': '/oarbot_silver/azure_kinect'}


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


class Adapter(Node):
    def __init__(self, args):
        super().__init__('sam_observation_shadow_'+args.camera)
        self.args, self.frames, self.info = args, OrderedDict(), None
        self.pending, self.counts = OrderedDict(), Counter()
        self.last = -1
        self.rgb_source = getattr(args, 'rgb_source', 'raw')
        self.camera, self.signature = None, None
        settings = yaml.safe_load((args.cell_dir/f'perception_{args.camera}.yaml').read_text())['/**']['ros__parameters']
        ns = NAMESPACES[args.camera]
        workspace = yaml.safe_load((args.cell_dir/'perception_workspace.yaml').read_text())
        settings = {**settings, **workspace.get(ns+'/fabric_perception', {}).get('ros__parameters', {})}
        self.settings = settings
        self.bridge, self.tf = CvBridge(), Buffer()
        self.listener = TransformListener(self.tf, self)
        self.workspace_frame = settings.get('workspace_box_frame', '')
        depth_range = settings.get('workspace_depth_range_m')
        self.workspace = SparseDepthWorkspace(None if depth_range == [0., 0.] else depth_range,
            settings.get('workspace_box_m') if self.workspace_frame else None)
        self.static = None
        if settings.get('static_exclusion_mask'):
            self.static = cv2.imread(settings['static_exclusion_mask'], cv2.IMREAD_GRAYSCALE)
            if self.static is None:
                raise ValueError('Cannot read configured static exclusion mask')
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(FabricObservations, f'/fabric/sam_shadow/{args.camera}/observations', self.qos)
        self.create_subscription(CameraInfo, ns+'/rgb/camera_info', self.calibration, self.qos)
        self.create_subscription(CompressedImage, f'/fabric/sam_shadow/{args.camera}/mask/compressed', self.mask, self.qos)
        rgb_topic=(ns+'/rgb/image_raw' if self.rgb_source=='raw' else
            f'/fabric/sam_shadow/{args.camera}/'+('rgb/compressed' if self.rgb_source=='relay' else 'glove_mask/compressed'))
        self.sync = ApproximateTimeSynchronizer([
            Subscriber(self, Image if self.rgb_source == 'raw' else CompressedImage,
                       rgb_topic, qos_profile=self.qos),
            Subscriber(self, Image, ns+'/depth_to_rgb/image_raw', qos_profile=self.qos)],
            8 if self.rgb_source=='glove-mask' else 5, .015)
        self.sync.registerCallback(self.capture)
        self.log = args.out.open('w', buffering=1)
        self.rejected = args.out.with_suffix('.rejected.jsonl').open('w', buffering=1)

    def calibration(self, info):
        self.info = info
        signature=(info.width,info.height,tuple(info.k),tuple(info.d))
        if signature != self.signature:
            self.camera=Camera(info.width,info.height,info.k,info.d)
            self.signature=signature
            self.workspace.prepare(self.camera)

    def capture(self, rgb, depth):
        stamp = stamp_ns(rgb.header.stamp)
        self.frames[stamp] = (rgb, depth, self.info)
        while len(self.frames) > 8:
            self.frames.popitem(last=False)
        pending = self.pending.pop(stamp, None)
        if pending is not None:
            self.mask(pending)

    def mask(self, message):
        capture = stamp_ns(message.header.stamp)
        begin = time.perf_counter()
        age = (self.get_clock().now().nanoseconds-capture)/1e9
        if capture <= self.last or not 0 <= age <= self.args.max_age:
            self.counts['stale_duplicate_future'] += 1
            self.rejected.write(json.dumps(dict(stamp_ns=capture, reason='arrival_age_or_order',
                mask_arrival_age_ms=age*1000))+'\n')
            return
        pair = self.frames.pop(capture, None)
        if pair is None:
            self.pending[capture] = message
            while len(self.pending) > 5:
                self.pending.popitem(last=False)
            self.counts['waiting_for_exact_rgb'] += 1
            return
        try:
            rgb, depth, info = pair
            if (info is None or message.format != 'png' or not message.header.frame_id
                    or len({message.header.frame_id, rgb.header.frame_id, depth.header.frame_id, info.header.frame_id}) != 1
                    or (depth.width, depth.height) != (info.width, info.height)
                    or abs(capture-stamp_ns(depth.header.stamp)) > 15_000_000
                    or info.distortion_model not in ('plumb_bob', 'rational_polynomial', '')
                    or info.binning_x > 1 or info.binning_y > 1
                    or info.roi.x_offset or info.roi.y_offset or info.roi.width not in (0,info.width)
                    or info.roi.height not in (0,info.height)):
                raise ValueError('SAM/RGB/depth/calibration capture geometry or registration mismatch')
            stage = time.perf_counter()
            mask = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_UNCHANGED)
            if mask is None:
                raise ValueError('Invalid PNG mask')
            glove_mask=None
            if self.rgb_source == 'raw':
                if (rgb.width, rgb.height) != (info.width, info.height):
                    raise ValueError('Raw RGB dimensions disagree with calibration')
                bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
            elif self.rgb_source=='relay':
                if rgb.format != 'jpeg':
                    raise ValueError('Expected timestamp-preserving JPEG relay data')
                bgr = cv2.imdecode(np.frombuffer(rgb.data, np.uint8), cv2.IMREAD_COLOR)
                if bgr is None:
                    raise ValueError('Invalid relay JPEG')
            else:
                if rgb.format!='png':raise ValueError('Expected lossless raw-HSV glove PNG')
                glove_mask=cv2.imdecode(np.frombuffer(rgb.data,np.uint8),cv2.IMREAD_UNCHANGED)
                if glove_mask is None or glove_mask.shape!=(info.height,info.width):
                    raise ValueError('Invalid glove PNG geometry')
                bgr=None
            if bgr is not None and bgr.shape[:2] != (info.height, info.width):
                raise ValueError('Decoded RGB dimensions disagree with calibration')
            metres = depth_metres(self.bridge.imgmsg_to_cv2(depth, 'passthrough'), depth.encoding)
            decoded = time.perf_counter()
            signature = (info.width, info.height, tuple(info.k), tuple(info.d))
            if signature != self.signature:
                self.camera = Camera(info.width, info.height, info.k, info.d)
                self.signature = signature
            camera = self.camera
            transform = None
            if self.workspace_frame:
                tf = self.tf.lookup_transform(self.workspace_frame, depth.header.frame_id, Time.from_msg(depth.header.stamp)).transform
                q,t = tf.rotation,tf.translation
                transform = (rotation_matrix([q.x,q.y,q.z,q.w]), [t.x,t.y,t.z])
            roi = self.workspace.mask(metres, mask, camera, transform)
            gated = time.perf_counter()
            sheet, contours, valid, variance, pixels, points, fraction = evidence(
                bgr, mask, metres, camera, self.settings, roi, self.static,glove_mask)
            analysed = time.perf_counter()
            output = FabricObservations(header=rgb.header, camera_id=self.args.camera, camera_info=info,
                depth_stamp=depth.header.stamp, segmentation_source='sam2.1_tiny:sha256:'+self.args.checkpoint_sha256+':prompted_shadow:heuristic_weight_0.5',
                depth_source='raw_registered_quality_gated', uv_source='unavailable', valid_depth_fraction=fraction)
            for contour, weights, hole in contours:
                output.boundaries.append(Boundary2D(is_hole=hole, confidence=weights.tolist(),
                    pixels=[Point32(x=float(x),y=float(y)) for x,y in contour]))
            for pixel, point in zip(pixels, points):
                x,y=pixel
                output.depth.append(DepthObservation(u=float(x), v=float(y),
                    position=Point32(x=float(point[0]),y=float(point[1]),z=float(point[2])),
                    axial_variance=float(variance[y,x]),quality=.5))
            publication_age = (self.get_clock().now().nanoseconds-capture)/1e9
            timings = dict(rgb_source=self.rgb_source, decode_ms=1000*(decoded-stage),
                tf_gate_ms=1000*(gated-decoded), evidence_ms=1000*(analysed-gated),
                message_ms=1000*(time.perf_counter()-analysed), callback_ms=1000*(time.perf_counter()-begin))
            if publication_age > self.args.max_age:
                self.counts['processing_expired'] += 1
                self.rejected.write(json.dumps(dict(stamp_ns=capture, reason='processing_expired',
                    mask_arrival_age_ms=age*1000, completed_age_ms=publication_age*1000, **timings))+'\n')
                return
            if not np.any(sheet):
                self.counts['empty_mask'] += 1
                return
            self.pub.publish(output)
            self.last = capture
            self.counts['published'] += 1
            self.log.write(json.dumps(dict(stamp_ns=capture, publication_age_ms=publication_age*1000,
                depth_samples=len(output.depth), boundary_points=sum(len(b.pixels) for b in output.boundaries),
                depth_fraction=fraction, sheet_pixels=int(np.count_nonzero(sheet)), **timings))+'\n')
        except (ValueError, cv2.error, CvBridgeError, TransformException) as error:
            self.counts[str(error)] += 1


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera',choices=NAMESPACES,required=True)
    p.add_argument('--cell-dir',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=1200)
    p.add_argument('--max-age',type=float,default=.25)
    p.add_argument('--rgb-source',choices=('raw','relay','glove-mask'),default='raw',
                   help='Use the exact relay JPEG that SAM saw to avoid a second full-resolution raw RGB subscription')
    p.add_argument('--checkpoint-sha256',default='7402e0d864fa82708a20fbd15bc84245c2f26dff0eb43a4b5b93452deb34be69')
    a=p.parse_args()
    if not 0<a.seconds<=1800 or not 0<a.max_age<=.35:
        p.error('Expected a bounded duration and capture age at most 350 ms; default remains 250 ms')
    a.out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init();cv2.setNumThreads(1)
    node=Adapter(a);end=time.monotonic()+a.seconds
    try:
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(json.dumps(dict(node.counts)),flush=True)
        a.out.with_suffix('.summary.json').write_text(json.dumps(dict(node.counts),indent=2)+'\n')
        node.log.close();node.rejected.close();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':
    main()
