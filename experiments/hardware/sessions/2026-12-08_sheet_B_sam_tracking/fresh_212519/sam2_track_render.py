#!/usr/bin/env python3
"""Render saved RGB / tracked SAM masks as a synchronized diagnostic video and contact sheets.

    sam2_track_render.py CAPTURE TRACKING --rate 5
Uses camera source timestamps for alignment; it does not run inference or publish anything.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


CAMERAS = ('overhead', 'blue_wrist', 'silver_wrist')


def label(image, text):
    cv2.rectangle(image, (0, 0), (image.shape[1], 28), (25, 25, 25), -1)
    cv2.putText(image, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('tracking', type=Path)
    parser.add_argument('--rate', type=float, default=5)
    args = parser.parse_args()
    records, times = {}, {}
    protocol = json.loads((args.capture / 'protocol.json').read_text())
    for camera in CAMERAS:
        records[camera] = [json.loads(line) for line in (args.capture / camera / 'frames.jsonl').read_text().splitlines()]
        times[camera] = np.array([row['relative_sec'] for row in records[camera]])
    out = args.tracking / 'tracking.mp4'
    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*'mp4v'), args.rate, (1280, 1080))
    if not writer.isOpened():
        raise RuntimeError('MP4 video writer unavailable')
    key_times = [0., 5., 10., 15., 17., 20., 23., 27., 29.]
    panels = {camera: [] for camera in CAMERAS}
    timeline = np.arange(0, protocol['duration_sec'], 1/args.rate)
    try:
        for when in timeline:
            frame_tiles = []
            for camera in CAMERAS:
                i = int(np.argmin(np.abs(times[camera]-when)))
                record = records[camera][i]
                index = record['index']
                raw = cv2.imread(str(args.capture / camera / 'rgb' / f'{index:06d}.jpg'))
                raw = cv2.resize(raw, (640, 360))
                masked = cv2.imread(str(args.tracking / camera / 'overlays' / f'{index:06d}.jpg'))
                if masked is None:
                    masked = label(raw.copy(), 'No tracked mask for this frame')
                masked = cv2.resize(masked, (640, 360))
                left = label(raw.copy(), f'{camera}: {record["relative_sec"]:.2f} s RGB')
                right = label(masked, f'{camera}: {record["relative_sec"]:.2f} s SAM tracking')
                frame_tiles.append(np.hstack((left, right)))
                if any(abs(when-key) < .01 for key in key_times):
                    panels[camera].append(right.copy())
            writer.write(np.vstack(frame_tiles))
    finally:
        writer.release()
    for camera, images in panels.items():
        rows = []
        for offset in range(0, len(images), 3):
            row = images[offset:offset+3]
            while len(row) < 3:
                row.append(np.zeros((360, 640, 3), np.uint8))
            rows.append(np.hstack(row))
        cv2.imwrite(str(args.tracking / f'{camera}_contact.jpg'), np.vstack(rows))
    check = cv2.VideoCapture(str(out))
    ok, first = check.read()
    count = int(check.get(cv2.CAP_PROP_FRAME_COUNT))
    check.release()
    if not ok or count != len(timeline):
        raise RuntimeError(f'Video validation failed: readable={ok}, frames={count}, expected={len(timeline)}')
    (args.tracking / 'video.json').write_text(json.dumps(dict(path=str(out), frames=count, rate=args.rate,
                                                            key_times=key_times), indent=2)+'\n')
    print(f'{out}: {count} frames, {count/args.rate:g} s; 3 camera contact sheets')


if __name__ == '__main__':
    main()
