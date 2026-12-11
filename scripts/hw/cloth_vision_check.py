#!/usr/bin/env python3
"""Inspect recorded RGB-D with the exact cell segmentation and workspace settings; no ROS graph or commands.

Capture with glove_check.py --save-root-pose. Reports selected-mask depth support, not segmentation accuracy.
    cloth_vision_check.py CAPTURE --cell CELL --out OUTPUT [--workspace candidate_workspace.yaml]
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from fabric_perception.core import Camera, DepthProcessor, DepthWorkspace, Segmenter, depth_metres
from glove_check import detector_from, load_params, rotation_matrix


NAMESPACES = {'overhead': '/nuc', 'blue_wrist': '/oarbot_blue/azure_kinect',
              'silver_wrist': '/oarbot_silver/azure_kinect'}


def transform(record):
    result = np.eye(4)
    result[:3, :3] = rotation_matrix(*record['rotation_xyzw'])
    result[:3, 3] = record['translation']
    return result


def tile(image, label):
    image = cv2.resize(image, (640, 360))
    cv2.rectangle(image, (0, 0), (640, 34), (25, 25, 25), -1)
    cv2.putText(image, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
    return image


def inspect(capture, cell, workspace, output):
    anchors = yaml.safe_load((cell / 'calibration.yaml').read_text())['transforms']
    overlay = yaml.safe_load(workspace.read_text())
    rows, previews = [], []
    for camera_id, namespace in NAMESPACES.items():
        params = load_params(cell / f'perception_{camera_id}.yaml')
        params.update(overlay.get(namespace + '/fabric_perception', {}).get('ros__parameters', {}))
        if params.get('segmentation_backend', 'hsv') != 'hsv' or params.get('static_exclusion_mask'):
            raise ValueError('This diagnostic supports the HSV profile without a static robot mask')
        detector = detector_from(params)
        segmenter = Segmenter(cloth_max_value=params['cloth_max_value'],
                              cloth_max_saturation=params['cloth_max_saturation'],
                              cloth_dark_value=params.get('cloth_dark_value', -1),
                              min_component_area=params['min_component_area'], roi=params['workspace_roi'])
        depth_range = params.get('workspace_depth_range_m')
        crop = DepthWorkspace(None if depth_range == [0., 0.] else depth_range,
                              params.get('workspace_box_m') if params.get('workspace_box_frame') else None,
                              params.get('workspace_depth_fill_px', 0))
        depth_processor = DepthProcessor(params['min_depth_m'], params['max_depth_m'],
                                         params['depth_edge_threshold_m'], params['depth_noise_floor_m'],
                                         params['depth_noise_scale'], params['sample_stride'], params['max_depth_samples'])
        previewed = False
        for color in sorted((capture / camera_id).glob('*/*_color.png')):
            stem = color.name.removesuffix('_color.png')
            pose_file = color.with_name(stem + '_pose.json')
            row = dict(camera=camera_id, frame=str(color.relative_to(capture)))
            if not pose_file.exists():
                rows.append(dict(row, error='capture-time root pose missing')); continue
            info = json.loads((color.parent / 'camera_info.json').read_text())
            camera = Camera(info['width'], info['height'], info['k'], info['d'])
            bgr = cv2.imread(str(color))
            depth = depth_metres(cv2.imread(str(color.with_name(stem + '_depth.png')), cv2.IMREAD_UNCHANGED), '16UC1')
            if bgr.shape[:2] != depth.shape or depth.shape != (camera.height, camera.width):
                raise ValueError(f'{color}: registered RGB/depth geometry mismatch')
            world = None
            if crop.box is not None:
                pose = json.loads(pose_file.read_text())
                anchor = next(a for a in anchors if a['parent'] == params['workspace_box_frame']
                              and a['child'] == pose['root'])
                matrix = transform(anchor) @ np.array(pose['T_root_rgb'])
                world = (matrix[:3, :3], matrix[:3, 3])
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            gloves, _ = detector.detect(bgr, camera.k, camera.distortion,
                                        depth=depth if params['tag_use_depth'] else None, hsv=hsv)
            depth_roi = crop.mask(depth, camera, world)
            sheet, _, _, _, _ = segmenter.infer(bgr, gloves, hsv=hsv, depth_roi=depth_roi)
            valid, _, _, points, fraction = depth_processor.process(depth, sheet, camera)
            row.update(mask_pixels=int(np.count_nonzero(sheet)), valid_depth_pixels=int(valid.sum()),
                       valid_depth_fraction=fraction, depth_points=len(points),
                       saturation_max=params['cloth_max_saturation'], value_max=params['cloth_max_value'],
                       dark_value=params.get('cloth_dark_value', -1))
            rows.append(row)
            name = camera_id + '_' + stem
            cv2.imwrite(str(output / (name + '_mask.png')), sheet)
            overlay_image = bgr.copy()
            overlay_image[sheet > 0] = (.45 * overlay_image[sheet > 0] + .55 * np.array([255, 0, 255])).astype(np.uint8)
            support = bgr.copy()
            support[valid] = (.3 * support[valid] + .7 * np.array([0, 255, 0])).astype(np.uint8)
            if not previewed:
                previews.append(np.hstack([tile(bgr, camera_id + ': RGB'), tile(overlay_image, 'Selected sheet: magenta'),
                                           tile(support, f'Valid depth: {fraction:.0%} of selected mask')]))
                previewed = True
        subset = [r for r in rows if r['camera'] == camera_id and 'error' not in r]
        print(camera_id + ': ' + (f'{len(subset)} frames, mask median '
              f'{np.median([r["mask_pixels"] for r in subset]):.0f} px, depth support median '
              f'{np.median([r["valid_depth_fraction"] for r in subset]):.1%}' if subset else 'no usable capture-time poses'))
    (output / 'metrics.json').write_text(json.dumps(rows, indent=2) + '\n')
    if previews:
        cv2.imwrite(str(output / 'contact.jpg'), np.vstack(previews))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--cell', required=True, type=Path)
    parser.add_argument('--workspace', type=Path)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    inspect(args.capture, args.cell, args.workspace or args.cell / 'perception_workspace.yaml', args.out)


if __name__ == '__main__':
    main()
