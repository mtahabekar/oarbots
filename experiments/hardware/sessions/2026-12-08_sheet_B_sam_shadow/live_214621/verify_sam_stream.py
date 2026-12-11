import json
from pathlib import Path
import sys
sys.path.insert(0, '/home/taha/ros2_colcon_ws/src/oarbots/scripts/hw')
import numpy as np
from PIL import Image
import torch
from sam2.build_sam import build_sam2_video_predictor
from sam2_stream import SamStream
root = Path('/home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_sam_tracking/fresh_212519')
torch.set_num_threads(4)
p = build_sam2_video_predictor('configs/sam2.1/sam2.1_hiera_t.yaml', '/tmp/sheet_b_sam2/sam2.1_hiera_tiny.pt', device='cuda', apply_postprocessing=False)
s = SamStream(p)
prompt = json.loads((root/'prompts.json').read_text())['silver_wrist']
ious = []
with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
    for i, frame in enumerate(sorted((root/'silver_wrist/rgb').glob('*.jpg'))):
        mask, score, index = s.initialise('silver_wrist', frame.read_bytes(), prompt) if i == 0 else s.process('silver_wrist', frame.read_bytes())
        expected = np.array(Image.open(root/'tracking/silver_wrist/masks'/f'{i:06d}.png')) > 0
        union = np.count_nonzero(mask | expected)
        ious.append(float(np.count_nonzero(mask & expected)/union) if union else 1.)
        assert index == i
        assert len(s.states['silver_wrist']['images'].frames) <= 3
        assert len(s.states['silver_wrist']['output_dict_per_obj'][0]['non_cond_frame_outputs']) <= 32
print(json.dumps(dict(frames=len(ious), minimum_iou=min(ious), mean_iou=float(np.mean(ious)), last_iou=ious[-1])) )
assert min(ious) > .999, 'Bounded streaming changed the saved reference masks'
