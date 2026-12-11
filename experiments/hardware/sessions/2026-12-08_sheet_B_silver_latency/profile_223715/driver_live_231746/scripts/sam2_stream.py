"""Bounded, append-only single-object SAM 2 video states for a live shadow experiment.

Uses the official video predictor and preprocessing. Each camera has independent conditioning/memory;
the model weights are shared. The initial conditioning output and 32 recent outputs are retained.
"""
import io
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image
import torch


class FrameWindow:
    def __init__(self, first):
        self.frames = {0: first}
        self.latest = 0

    def append(self, value):
        self.latest += 1
        self.frames[self.latest] = value
        for index in list(self.frames):
            if index != 0 and index < self.latest-1:
                del self.frames[index]
        return self.latest

    def __len__(self):
        return self.latest+1

    def __getitem__(self, index):
        return self.frames[index]


def prune_history(state, current, keep=32):
    cutoff = current-keep+1
    for obj, output in state['output_dict_per_obj'].items():
        for index in list(output['non_cond_frame_outputs']):
            if index < cutoff:
                del output['non_cond_frame_outputs'][index]
        tracked = state['frames_tracked_per_obj'][obj]
        for index in list(tracked):
            if index != 0 and index < cutoff:
                del tracked[index]


class SamStream:
    def __init__(self, predictor, keep=32):
        self.predictor, self.keep, self.states = predictor, keep, {}
        needed = max(predictor.max_obj_ptrs_in_encoder,
                     predictor.num_maskmem*predictor.memory_temporal_stride_for_eval)
        if keep < needed:
            raise ValueError(f'History must retain at least {needed} outputs for this model')
        self.mean = torch.tensor([.485, .456, .406], dtype=torch.float32)[:, None, None]
        self.std = torch.tensor([.229, .224, .225], dtype=torch.float32)[:, None, None]

    def initialise(self, camera, jpeg, prompt):
        # Independent camera invocations are separate CUDA-graph steps. Persistent video outputs in
        # the official VOS predictor are cloned outside the compiled components.
        torch.compiler.cudagraph_mark_step_begin()
        # Feed the original JPEG to the official loader; avoid a lossy bootstrap re-encode.
        with tempfile.TemporaryDirectory(prefix='sam-shadow-init-') as folder:
            (Path(folder)/'000000.jpg').write_bytes(jpeg)
            state = self.predictor.init_state(folder, offload_video_to_cpu=True, offload_state_to_cpu=True)
        state['images'] = FrameWindow(state['images'][0])
        # Object-pointer positional encoding uses min(num_frames, max_obj_ptrs). A stream has no known
        # final length: use that full horizon from startup, matching a normal video of >=16 frames.
        state['num_frames'] = self.predictor.max_obj_ptrs_in_encoder
        self.predictor.add_new_points_or_box(state, frame_idx=0, obj_id=1,
            points=np.asarray(prompt['points'], dtype=np.float32), labels=np.asarray(prompt['labels']),
            box=np.asarray(prompt['box']) if 'box' in prompt else None)
        self.states[camera] = state
        return self._track(camera, 0)

    def process(self, camera, jpeg):
        return self.process_prepared(camera, self.prepare(camera, jpeg))

    def prepare(self, camera, jpeg):
        """CPU-only preprocessing; safe to run ahead of the GPU worker."""
        state = self.states[camera]
        image = Image.open(io.BytesIO(jpeg)).convert('RGB')
        if image.size != (state['video_width'], state['video_height']):
            raise ValueError('Image geometry changed during SAM tracking')
        # Match sam2.utils.misc._load_img_as_tensor, including Pillow's resize and normalisation.
        values = np.asarray(image.resize((self.predictor.image_size, self.predictor.image_size)),
                            dtype=np.float32)/255.
        tensor = torch.from_numpy(values).permute(2, 0, 1)
        tensor = (tensor-self.mean)/self.std
        return tensor

    def process_prepared(self, camera, tensor):
        state = self.states[camera]
        if tuple(tensor.shape) != (3, self.predictor.image_size, self.predictor.image_size):
            raise ValueError('Prepared image has the wrong SAM input shape')
        index = state['images'].append(tensor)
        state['num_frames'] = max(index+1, self.predictor.max_obj_ptrs_in_encoder)
        result = self._track(camera, index)
        prune_history(state, index, self.keep)
        return result

    def _track(self, camera, index):
        torch.compiler.cudagraph_mark_step_begin()
        state = self.states[camera]
        frame, ids, masks = next(self.predictor.propagate_in_video(
            state, start_frame_idx=index, max_frame_num_to_track=0))
        if frame != index or ids != [1]:
            raise RuntimeError('Unexpected SAM frame/object output')
        mask = (masks[0, 0] > 0).cpu().numpy()
        bucket = 'cond_frame_outputs' if index == 0 else 'non_cond_frame_outputs'
        score = state['output_dict_per_obj'][0][bucket][index]['object_score_logits']
        return mask, float(score.item()), index
