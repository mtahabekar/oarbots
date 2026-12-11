#!/usr/bin/env python3
"""Read-only camera/JPEG arrival timing probe for staged transport comparisons; no raw RGB subscription."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import CameraInfo,CompressedImage


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--phase-file',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=65)
    a=p.parse_args()
    if not 0<a.seconds<=180:p.error('Duration must be in (0,180] seconds')
    a.out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=Node('sam_latency_probe');qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    log=a.out.open('w',buffering=1);counts=Counter()
    def received(m,kind):
        stamp=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
        phase=a.phase_file.read_text().strip()
        row=dict(time=time.time(),phase=phase,kind=kind,stamp_ns=stamp,
                 age_ms=(node.get_clock().now().nanoseconds-stamp)/1e6)
        counts[phase+'_'+kind]+=1;log.write(json.dumps(row)+'\n')
    subs=[node.create_subscription(CameraInfo,'/oarbot_silver/azure_kinect/rgb/camera_info',lambda m:received(m,'camera_info'),qos),
          node.create_subscription(CompressedImage,'/fabric/sam_shadow/silver_wrist/rgb/compressed',lambda m:received(m,'jpeg'),qos)]
    end=time.monotonic()+a.seconds
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        log.close();node.destroy_node();rclpy.try_shutdown();print(json.dumps(counts),flush=True)


if __name__=='__main__':main()
