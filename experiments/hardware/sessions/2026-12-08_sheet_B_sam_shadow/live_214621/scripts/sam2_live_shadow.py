#!/usr/bin/env python3
"""Three-camera live SAM timing experiment. Publishes only dedicated shadow masks, never robot commands.

First run --prepare to freeze timestamped JPEGs, then provide prompts for those exact images. Live tracking
uses latest-frame slots and bounded SAM memory. The estimator continues consuming its existing observations.
"""
import argparse
import json
from pathlib import Path
import threading
import time
import subprocess

import numpy as np
from PIL import Image, ImageDraw
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image as RosImage
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped

CAMERAS = ('overhead', 'blue_wrist', 'silver_wrist')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--prepare', action='store_true')
    p.add_argument('--initial', type=Path)
    p.add_argument('--prompts', type=Path)
    p.add_argument('--checkpoint', default='/tmp/sheet_b_sam2/sam2.1_hiera_tiny.pt')
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--rate', type=float, default=5)
    p.add_argument('--spoken-cues', action='store_true')
    a = p.parse_args()
    if not 0 < a.seconds <= 180 or not 0 < a.rate <= 5:
        p.error('Expected 0 < seconds <= 180 and 0 < rate <= 5')
    if not a.prepare and (not a.initial or not a.prompts):
        p.error('--initial and --prompts are required for tracking')
    a.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('sam_live_shadow')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    slots, received, lock = {}, {c: 0 for c in CAMERAS}, threading.Lock()
    events = []
    logs = (a.out/'ros.jsonl').open('w', buffering=1)
    def diagnostic(topic, msg):
        record = dict(time=time.time(), topic=topic, status=[dict(name=s.name,
            level=int.from_bytes(s.level, 'little') if isinstance(s.level, bytes) else int(s.level),
            message=s.message, values={v.key: v.value for v in s.values}) for s in msg.status])
        logs.write(json.dumps(record)+'\n')
        if topic == '/fabric/twin/status' and any(s['values'].get('commands_enabled', '').lower() == 'true'
                                                  for s in record['status']):
            events.append(dict(time=time.time(), error='twin_commands_enabled'))
    subs = []
    for topic in ('/fabric/twin/status', '/fabric/estimator_status',
                  '/oarbot_blue/diagnostics', '/oarbot_silver/diagnostics'):
        subs.append(node.create_subscription(DiagnosticArray, topic, lambda m, t=topic: diagnostic(t, m), 10))
    def deadman(m):
        if m.data:
            events.append(dict(time=time.time(), error='deadman_on'))
    subs.append(node.create_subscription(Bool, '/tablet_gui/deadman', deadman, qos))
    def command(topic, m):
        v = m.twist
        if any(x != 0 for x in (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)):
            events.append(dict(time=time.time(), error='nonzero_command', topic=topic))
    for robot in ('blue', 'silver'):
        for topic in (f'/oarbot_{robot}/fabric_cbf/cmd_world', f'/fabric/sam_shadow/blocked_commands/{robot}'):
            subs.append(node.create_subscription(TwistStamped, topic, lambda m, t=topic: command(t, m), 10))
    for camera in CAMERAS:
        def receive(m, c=camera):
            stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
            with lock:
                received[c] += 1
                slots[c] = dict(jpeg=bytes(m.data), header=m.header, stamp=stamp, received=time.time())
        subs.append(node.create_subscription(CompressedImage, f'/fabric/sam_shadow/{camera}/rgb/compressed', receive, qos))
    def spin_node():
        try:
            rclpy.spin(node)
        except rclpy.executors.ExternalShutdownException:
            pass
        except Exception as error:
            events.append(dict(time=time.time(), error=f'ROS receiver failed: {error}'))
    spin = threading.Thread(target=spin_node, daemon=True)
    spin.start()
    records, started = [], None
    try:
        deadline = time.monotonic()+20
        while len(slots) < len(CAMERAS) and time.monotonic() < deadline:
            if events:
                raise RuntimeError(events[-1])
            time.sleep(.05)
        if len(slots) != len(CAMERAS):
            raise RuntimeError(f'Missing camera relays: {set(CAMERAS)-set(slots)}')
        if a.prepare:
            with lock:
                frozen = dict(slots)
            metadata = {}
            for c, frame in frozen.items():
                if not 0 <= time.time()-frame['stamp'] <= .5:
                    raise RuntimeError(f'{c}: stale preparation image')
                (a.out/f'{c}.jpg').write_bytes(frame['jpeg'])
                metadata[c] = {k: v for k, v in frame.items() if k not in ('jpeg', 'header')}
            (a.out/'initial.json').write_text(json.dumps(metadata, indent=2)+'\n')
            print('Saved three fresh initial JPEGs', flush=True)
            return
        import torch
        from sam2.build_sam import build_sam2_video_predictor
        from sam2_stream import SamStream
        torch.set_num_threads(4)
        predictor = build_sam2_video_predictor('configs/sam2.1/sam2.1_hiera_t.yaml', a.checkpoint,
                                               device='cuda', apply_postprocessing=False)
        stream = SamStream(predictor)
        prompts = json.loads(a.prompts.read_text())
        publishers = {c: node.create_publisher(RosImage, f'/fabric/sam_shadow/{c}/mask', qos) for c in CAMERAS}
        last, next_due, previous, preview_due = {}, {}, {}, {}
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16), (a.out/'frames.jsonl').open('w', buffering=1) as log:
            for c in CAMERAS:
                stream.initialise(c, (a.initial/f'{c}.jpg').read_bytes(), prompts[c])
                last[c], next_due[c], preview_due[c] = 0., 0., 0.
            torch.cuda.synchronize()
            started = time.time()
            print(f'LIVE TRACKING START {started:.6f}, {a.seconds:g} seconds', flush=True)
            cues = [(0, 'Live tracking started. Hold steady.'),
                    (15, 'Gently move the free corners a few centimeters, keeping slack.'),
                    (35, 'Briefly fold one corner inward.'),
                    (45, 'Reopen the corner and hold steady.'),
                    (60, 'Capture complete. You can put down the free corners.')]
            end = time.monotonic()+a.seconds
            while time.monotonic() < end:
                if a.spoken_cues and cues and time.time()-started >= cues[0][0]:
                    subprocess.Popen(['spd-say', cues.pop(0)[1]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                did_work = False
                for c in CAMERAS:
                    now = time.monotonic()
                    if now < next_due[c]:
                        continue
                    with lock:
                        frame = slots[c]
                    age = time.time()-frame['stamp']
                    if frame['stamp'] <= last[c] or not 0 <= age <= .25:
                        continue
                    did_work = True
                    begin = time.perf_counter()
                    mask, score, index = stream.process(c, frame['jpeg'])
                    torch.cuda.synchronize()
                    inference_ms = 1000*(time.perf_counter()-begin)
                    message = RosImage(header=frame['header'], height=mask.shape[0], width=mask.shape[1],
                                       encoding='mono8', step=mask.shape[1], data=(mask.astype(np.uint8)*255).tobytes())
                    publishers[c].publish(message)
                    published = time.time()
                    old = previous.get(c)
                    union = np.count_nonzero(mask | old) if old is not None else 0
                    state = stream.states[c]
                    row = dict(camera=c, index=index, source_stamp=frame['stamp'], published=published,
                               received_age_ms=1000*(frame['received']-frame['stamp']),
                               selected_age_ms=age*1000, processing_ms=inference_ms,
                               published_age_ms=1000*(published-frame['stamp']), mask_pixels=int(mask.sum()),
                               temporal_iou=float(np.count_nonzero(mask & old)/union) if union else None,
                               object_presence_logit=score, retained_images=len(state['images'].frames),
                               retained_outputs=len(state['output_dict_per_obj'][0]['non_cond_frame_outputs']))
                    log.write(json.dumps(row)+'\n')
                    records.append(row)
                    previous[c], last[c], next_due[c] = mask, frame['stamp'], now+1/a.rate
                    # Sparse previews rather than saving every full-resolution mask/overlay on the timing path.
                    if now >= preview_due[c]:
                        import io
                        rgb = np.array(Image.open(io.BytesIO(frame['jpeg'])).convert('RGB'))
                        rgb[mask] = (.45*rgb[mask]+.55*np.array([255, 0, 255])).astype(np.uint8)
                        preview = Image.fromarray(rgb).resize((640, 360))
                        ImageDraw.Draw(preview).text((8, 8), f'{c} {published-started:.1f}s {row["published_age_ms"]:.0f}ms', fill='white')
                        preview.save(a.out/f'{c}_{index:06d}.jpg')
                        preview_due[c] = now+5
                if events:
                    raise RuntimeError(f'Shadow isolation condition changed: {events[-1]}')
                if not did_work:
                    time.sleep(.002)
            report = dict(started=started, ended=time.time(), received=received, events=events,
                          peak_gpu_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,
                          peak_gpu_reserved_mib=torch.cuda.max_memory_reserved()/1024**2,
                          note='Shadow masks only; existing HSV/depth observations still feed estimator. No ground truth.')
            for c in CAMERAS:
                rows = [r for r in records if r['camera'] == c]
                report[c] = dict(frames=len(rows), hz=len(rows)/(report['ended']-started),
                    empty=sum(r['mask_pixels'] == 0 for r in rows),
                    **{key+'_p50_p95_p99': np.percentile([r[key] for r in rows], [50, 95, 99]).round(2).tolist()
                       for key in ('received_age_ms', 'selected_age_ms', 'processing_ms', 'published_age_ms')}) if rows else dict(frames=0)
            (a.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps(report), flush=True)
            if a.spoken_cues:
                subprocess.Popen(['spd-say', 'Capture complete. You can put down the free corners.'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    finally:
        rclpy.try_shutdown()
        spin.join(timeout=3)
        node.destroy_node()
        logs.close()


if __name__ == '__main__':
    main()
