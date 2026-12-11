#!/usr/bin/env python3
"""Three-camera live SAM timing experiment. Publishes only dedicated shadow masks, never robot commands.

First run --prepare to freeze timestamped JPEGs, then provide prompts for those exact images. Live tracking
uses latest-frame slots and bounded SAM memory. Estimator inputs are selected by the separate shadow cell config.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import io
import json
import os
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
from std_msgs.msg import Bool,Header
from geometry_msgs.msg import TwistStamped
from fabric_state_msgs.msg import FabricObservations

CAMERAS = ('overhead', 'blue_wrist', 'silver_wrist')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--prepare', action='store_true')
    p.add_argument('--initial', type=Path)
    p.add_argument('--prompts', type=Path)
    p.add_argument('--checkpoint', default=os.path.join(os.environ.get('SAM_DEPS', os.path.expanduser('~/.local/share/fabric_sam2')), 'sam2.1_hiera_tiny.pt'))
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--rate', type=float, default=5)
    p.add_argument('--spoken-cues', action='store_true')
    p.add_argument('--optimized', action='store_true', help='Official SAM compiled VOS predictor; warm up before operator capture')
    p.add_argument('--warmup-capture', type=Path, help='Saved capture for compiled runtime warm-up before live initialization')
    p.add_argument('--start-file', type=Path, help='Wait after model warm-up for a file before loading fresh initial JPEGs/prompts')
    p.add_argument('--observation-inputs', choices=('existing', 'sam_shadow'), default='existing')
    p.add_argument('--protocol',choices=('fold','latency','run'),default='fold',
                   help='run: SAM for a real run (go / warm-up): up to 2 h, ends on SIGINT/SIGTERM; deadman presses and\n'
                        'robot commands are logged, not treated as faults (they are the run). No spoken cues.')
    a = p.parse_args()
    if not 0 < a.seconds <= (7200 if a.protocol == 'run' else 180) or not 0 < a.rate <= 5:
        p.error('Expected 0 < seconds <= 180 (7200 with --protocol run) and 0 < rate <= 5')
    run_mode = a.protocol == 'run'
    stop_run = threading.Event()
    if run_mode:
        import signal
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stop_run.set())
    if not a.prepare and (not a.initial or not a.prompts):
        p.error('--initial and --prompts are required for tracking')
    a.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('sam_live_shadow')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    slots, prepared, received, lock = {}, {}, {c: 0 for c in CAMERAS}, threading.Lock()
    stop_preprocess = threading.Event()
    preprocess_threads = []
    preview_pool = ThreadPoolExecutor(max_workers=1)
    events = []
    logs = (a.out/'ros.jsonl').open('w', buffering=1)
    observation_log = (a.out/'observations.jsonl').open('w', buffering=1)
    observation_records = []
    def diagnostic(topic, msg):
        record = dict(time=time.time(), topic=topic, status=[dict(name=s.name,
            level=int.from_bytes(s.level, 'little') if isinstance(s.level, bytes) else int(s.level),
            message=s.message, values={v.key: v.value for v in s.values}) for s in msg.status])
        logs.write(json.dumps(record)+'\n')
        if topic == '/fabric/twin/status' and any(s['values'].get('commands_enabled', '').lower() == 'true'
                                                  for s in record['status']):
            (logs.write(json.dumps(dict(time=time.time(), note='twin_commands_enabled'))+'\n') if run_mode else
             events.append(dict(time=time.time(), error='twin_commands_enabled')))
    subs = []
    for c in CAMERAS:
        def observation(m, c=c):
            record = dict(time=time.time(), camera=c, stamp_ns=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec,
                          camera_id=m.camera_id, segmentation_source=m.segmentation_source,
                          depth_samples=len(m.depth), boundary_points=sum(len(b.pixels) for b in m.boundaries),
                          valid_depth_fraction=m.valid_depth_fraction)
            observation_records.append(record)
            observation_log.write(json.dumps(record)+'\n')
        subs.append(node.create_subscription(FabricObservations, f'/fabric/sam_shadow/{c}/observations', observation, qos))
    for topic in ('/fabric/twin/status', '/fabric/estimator_status',
                  '/oarbot_blue/diagnostics', '/oarbot_silver/diagnostics'):
        subs.append(node.create_subscription(DiagnosticArray, topic, lambda m, t=topic: diagnostic(t, m), 10))
    def deadman(m):
        if m.data and not run_mode:
            events.append(dict(time=time.time(), error='deadman_on'))
    subs.append(node.create_subscription(Bool, '/tablet_gui/deadman', deadman, qos))
    def command(topic, m):
        v = m.twist
        if not run_mode and any(x != 0 for x in (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)):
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
                                               device='cuda', apply_postprocessing=False, vos_optimized=a.optimized)
        stream = SamStream(predictor)
        publishers = {c: node.create_publisher(RosImage, f'/fabric/sam_shadow/{c}/mask', qos) for c in CAMERAS}
        compressed = {c: node.create_publisher(CompressedImage, f'/fabric/sam_shadow/{c}/mask/compressed', qos) for c in CAMERAS}
        requested = {c: node.create_publisher(Header,f'/fabric/sam_shadow/{c}/requested_capture',10) for c in CAMERAS}
        last, next_due, previous, preview_due = {}, {}, {}, {}
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16), (a.out/'frames.jsonl').open('w', buffering=1) as log:
            if a.warmup_capture:
                warm_prompts = json.loads((a.warmup_capture/'prompts.json').read_text())
                warm = SamStream(predictor)
                for c in CAMERAS:
                    warm.initialise(c, (a.warmup_capture/c/'rgb/000000.jpg').read_bytes(), warm_prompts[c])
                # Exercise the entire pointer/memory horizon before admitting live captures.
                for i in range(1, 33):
                    for c in CAMERAS:
                        warm.process(c, (a.warmup_capture/c/'rgb'/f'{i:06d}.jpg').read_bytes())
                del warm
                print('MODEL WARMUP COMPLETE', flush=True)
            if a.start_file:
                print(f'WAITING FOR {a.start_file}', flush=True)
                deadline = time.monotonic()+600
                while not a.start_file.exists() and time.monotonic() < deadline and not events and not stop_run.is_set():
                    time.sleep(.05)
                if not a.start_file.exists() or events:
                    raise RuntimeError(f'Live initialization was not released: {events}')
            prompts = json.loads(a.prompts.read_text())
            for c in CAMERAS:
                stream.initialise(c, (a.initial/f'{c}.jpg').read_bytes(), prompts[c])
                last[c], next_due[c], preview_due[c] = 0., 0., 0.
            def preprocess(c):
                stamp = 0.
                try:
                    while not stop_preprocess.is_set():
                        with lock:
                            frame = slots[c]
                        if frame['stamp'] <= stamp or not 0 <= time.time()-frame['stamp'] <= .25:
                            stop_preprocess.wait(.002)
                            continue
                        begin = time.perf_counter()
                        tensor = stream.prepare(c, frame['jpeg'])
                        ready = dict(frame, tensor=tensor, preprocess_ms=1000*(time.perf_counter()-begin))
                        with lock:
                            prepared[c] = ready
                        stamp = frame['stamp']
                except Exception as error:
                    events.append(dict(time=time.time(), error=f'{c} preprocessing failed: {error}'))
            for c in CAMERAS:
                thread = threading.Thread(target=preprocess, args=(c,), daemon=True)
                preprocess_threads.append(thread)
                thread.start()
            deadline = time.monotonic()+5
            while len(prepared) != len(CAMERAS) and time.monotonic() < deadline and not events:
                time.sleep(.01)
            if len(prepared) != len(CAMERAS) or events:
                raise RuntimeError(f'Preprocessing not ready: {events}')
            def save_preview(c, jpeg, mask, index, elapsed, age):
                rgb = np.array(Image.open(io.BytesIO(jpeg)).convert('RGB').resize((640, 360)))
                small = np.array(Image.fromarray(mask).resize((640, 360), Image.Resampling.NEAREST))
                rgb[small] = (.45*rgb[small]+.55*np.array([255, 0, 255])).astype(np.uint8)
                preview = Image.fromarray(rgb)
                ImageDraw.Draw(preview).text((8, 8), f'{c} {elapsed:.1f}s {age:.0f}ms', fill='white')
                preview.save(a.out/f'{c}_{index:06d}.jpg')
            torch.cuda.synchronize()
            started = time.time()
            with lock:
                received_at_start = dict(received)
            print(f'LIVE TRACKING START {started:.6f}, {a.seconds:g} seconds', flush=True)
            cues = [(0, 'Live tracking started. Hold steady.'),
                    (15, 'Gently move the free corners a few centimeters, keeping slack.'),
                    (35, 'Briefly fold one corner inward.'),
                    (45, 'Reopen the corner and hold steady.'),
                    (60, 'Capture complete. You can put down the free corners.')]
            if a.protocol=='latency':
                cues=[(0,'Live latency test started. Hold steady with the glove tags visible.'),
                      (a.seconds/3,'Gently move the free corners a few centimeters, keeping slack and the tags visible.'),
                      (2*a.seconds/3,'Hold steady with the glove tags visible.')]
            end = time.monotonic()+a.seconds
            while time.monotonic() < end and not stop_run.is_set():
                if a.spoken_cues and cues and time.time()-started >= cues[0][0]:
                    subprocess.Popen(['spd-say', cues.pop(0)[1]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                did_work = False
                for c in CAMERAS:
                    now = time.monotonic()
                    if now < next_due[c]:
                        continue
                    with lock:
                        frame = prepared[c]
                    age = time.time()-frame['stamp']
                    if frame['stamp'] <= last[c] or not 0 <= age <= .25:
                        continue
                    did_work = True
                    begin = time.perf_counter()
                    requested[c].publish(frame['header'])
                    mask, score, index = stream.process_prepared(c, frame['tensor'])
                    torch.cuda.synchronize()
                    inference_ms = 1000*(time.perf_counter()-begin)
                    pixels = mask.astype(np.uint8)*255
                    if publishers[c].get_subscription_count():
                        message = RosImage(header=frame['header'], height=mask.shape[0], width=mask.shape[1],
                                           encoding='mono8', step=mask.shape[1], data=pixels.tobytes())
                        publishers[c].publish(message)
                    png = io.BytesIO()
                    Image.fromarray(pixels).save(png, format='PNG', compress_level=1)
                    compressed[c].publish(CompressedImage(header=frame['header'], format='png', data=png.getvalue()))
                    published = time.time()
                    old = previous.get(c)
                    union = np.count_nonzero(mask | old) if old is not None else 0
                    state = stream.states[c]
                    row = dict(camera=c, index=index, source_stamp=frame['stamp'], published=published,
                               received_age_ms=1000*(frame['received']-frame['stamp']),
                               selected_age_ms=age*1000, processing_ms=inference_ms,
                               preprocess_ms=frame['preprocess_ms'], compressed_mask_bytes=png.tell(),
                               published_age_ms=1000*(published-frame['stamp']), mask_pixels=int(mask.sum()),
                               temporal_iou=float(np.count_nonzero(mask & old)/union) if union else None,
                               object_presence_logit=score, retained_images=len(state['images'].frames),
                               retained_outputs=len(state['output_dict_per_obj'][0]['non_cond_frame_outputs']))
                    log.write(json.dumps(row)+'\n')
                    records.append(row)
                    previous[c], last[c], next_due[c] = mask, frame['stamp'], now+1/a.rate
                    # Sparse previews rather than saving every full-resolution mask/overlay on the timing path.
                    if now >= preview_due[c]:
                        preview_pool.submit(save_preview, c, frame['jpeg'], mask, index,
                                            published-started, row['published_age_ms'])
                        preview_due[c] = now+5
                if events:
                    raise RuntimeError(f'Shadow isolation condition changed: {events[-1]}')
                if not did_work:
                    time.sleep(.002)
            report = dict(started=started, ended=time.time(),
                          received={c: received[c]-received_at_start[c] for c in CAMERAS},
                          received_including_preparation=received, events=events,
                          optimized=a.optimized, mask_transport='timestamped binary PNG; mono8 only on subscriber demand',
                          peak_gpu_allocated_mib=torch.cuda.max_memory_allocated()/1024**2,
                          peak_gpu_reserved_mib=torch.cuda.max_memory_reserved()/1024**2,
                          observation_inputs=a.observation_inputs,
                          protocol=a.protocol,
                          note='Robot commands isolated. No ground truth mask accuracy.')
            report['sam_observations_received']={c: sum(r['camera']==c and started<=r['time']<=report['ended']
                                                       for r in observation_records) for c in CAMERAS}
            for c in CAMERAS:
                rows = [r for r in records if r['camera'] == c]
                report[c] = dict(frames=len(rows), hz=len(rows)/(report['ended']-started),
                    empty=sum(r['mask_pixels'] == 0 for r in rows),
                    **{key+'_p50_p95_p99': np.percentile([r[key] for r in rows], [50, 95, 99]).round(2).tolist()
                       for key in ('received_age_ms', 'selected_age_ms', 'preprocess_ms', 'processing_ms', 'published_age_ms')}) if rows else dict(frames=0)
            (a.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps(report), flush=True)
            if a.spoken_cues:
                subprocess.Popen(['spd-say', 'Capture complete. You can put down the free corners.'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    finally:
        stop_preprocess.set()
        for thread in preprocess_threads:
            thread.join(timeout=3)
        preview_pool.shutdown(wait=True)
        rclpy.try_shutdown()
        spin.join(timeout=3)
        node.destroy_node()
        logs.close()
        observation_log.close()


if __name__ == '__main__':
    main()
