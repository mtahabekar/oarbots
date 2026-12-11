"""Raw RGB silhouette and quality-gated registered depth for the isolated SAM experiment."""
import cv2
import numpy as np
from fabric_perception.core import Camera, DepthProcessor, DepthWorkspace, boundaries


class SparseDepthWorkspace:
    """Gate only raw returns under the proposed sheet; RGB boundaries remain independent of depth.

    Cache optical rays once per calibration, then transform the sparse candidate returns rather than
    projecting the entire 1080p image on every mask. No spatial fill is used for metric depth support.
    """
    def __init__(self, depth_range=None, box=None):
        self.spec = DepthWorkspace(depth_range, box)
        self.camera, self.rays = None, None

    def prepare(self, camera):
        if self.spec.box is not None and camera is not self.camera:
            y,x=np.indices((camera.height,camera.width))
            self.rays=camera.unproject(np.column_stack((x.ravel(),y.ravel())),np.ones(x.size))
            self.camera=camera

    def mask(self, depth, candidate, camera, transform=None):
        if self.spec.box is None and self.spec.depth_range is None:
            return None
        self.prepare(camera)
        valid=(candidate>0)&np.isfinite(depth)&(depth>0)
        if self.spec.depth_range is not None:
            lo,hi=self.spec.depth_range;valid&=(depth>=lo)&(depth<=hi)
        indices=np.flatnonzero(valid)
        result=np.zeros(depth.shape,np.uint8)
        if self.spec.box is not None:
            if transform is None:
                raise ValueError('Capture-time workspace transform required')
            rotation,translation=transform
            world=(self.rays[indices]*depth.ravel()[indices,None])@np.asarray(rotation).T+translation
            box=self.spec.box
            indices=indices[np.all((world>=box[:3])&(world<=box[3:]),axis=1)]
        result.ravel()[indices]=255
        return result


def evidence(bgr, mask, metres, camera, settings, depth_roi=None, static_exclusion=None, glove_mask=None):
    if (bgr is not None and mask.shape != bgr.shape[:2]) or metres.shape != mask.shape:
        raise ValueError('SAM mask, RGB and registered depth geometry must agree')
    if bgr is None and glove_mask is None:
        raise ValueError('RGB or its exact-capture glove mask is required')
    if glove_mask is not None and (glove_mask.shape != mask.shape or glove_mask.dtype != np.uint8
                                  or not ((glove_mask==0)|(glove_mask==255)).all()):
        raise ValueError('Glove mask must be binary mono8 in raw RGB geometry')
    if mask.dtype != np.uint8 or not ((mask == 0) | (mask == 255)).all():
        raise ValueError('SAM mask must be binary mono8')
    if static_exclusion is not None and static_exclusion.shape != mask.shape:
        raise ValueError('Static exclusion mask must match raw RGB geometry')
    x,y,w,h=cv2.boundingRect(mask)
    if not w or not h:
        return _evidence(bgr,mask,metres,camera,settings,depth_roi,static_exclusion,glove_mask)
    stride=settings.get('sample_stride',8)
    # All image operators have support under eight pixels. A 16-pixel margin preserves their results;
    # align the crop origin to the raw sampling grid and shift intrinsics/pixels together.
    x0=max(0,(x-16)//stride*stride);y0=max(0,(y-16)//stride*stride)
    x1=min(camera.width,((x+w+16+stride-1)//stride)*stride)
    y1=min(camera.height,((y+h+16+stride-1)//stride)*stride)
    crop=np.s_[y0:y1,x0:x1]
    k=camera.k.copy();k[0,2]-=x0;k[1,2]-=y0
    small_camera=Camera(x1-x0,y1-y0,k,camera.distortion)
    result=_evidence(bgr[crop] if bgr is not None else None,mask[crop],metres[crop],small_camera,settings,
        depth_roi[crop] if depth_roi is not None else None,
        static_exclusion[crop] if static_exclusion is not None else None,
        glove_mask[crop] if glove_mask is not None else None)
    sheet,contours,valid,variance,pixels,points,fraction=result
    offset=np.array([x0,y0])
    contours=[(p+offset,w,hole) for p,w,hole in contours]
    full_sheet=np.zeros(mask.shape,np.uint8);full_sheet[crop]=sheet
    full_valid=np.zeros(mask.shape,bool);full_valid[crop]=valid
    full_variance=np.zeros(mask.shape,np.float32);full_variance[crop]=variance
    return full_sheet,contours,full_valid,full_variance,pixels+offset,points,fraction


def _evidence(bgr, mask, metres, camera, settings, depth_roi=None, static_exclusion=None, glove_mask=None):
    sheet = mask.copy()
    if glove_mask is None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        occlusion = cv2.inRange(hsv, tuple(settings['glove_hsv_lower']), tuple(settings['glove_hsv_upper']))
    else:
        occlusion=glove_mask.copy()
    if static_exclusion is not None:
        if static_exclusion.shape != mask.shape:
            raise ValueError('Static exclusion mask geometry changed')
        occlusion |= static_exclusion
    occlusion = cv2.dilate(occlusion, np.ones((7, 7), np.uint8))
    sheet[occlusion > 0] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(sheet)
    keep = np.zeros(count, np.uint8)
    keep[1:] = np.uint8(stats[1:, cv2.CC_STAT_AREA] >= settings.get('min_component_area', 75))*255
    sheet = keep[labels]
    # SAM's object-presence score is not calibrated pixel confidence. Use the existing conservative
    # heuristic weight and explicitly mark provenance. Missing depth must not erase RGB silhouette evidence.
    confidence = np.full(mask.shape, .5, np.float32)
    contours = boundaries(sheet, confidence, occlusion, np.full(mask.shape, 255, np.uint8),
                         settings.get('max_boundary_points', 240))
    depth_sheet = sheet if depth_roi is None else cv2.bitwise_and(sheet, depth_roi)
    processor = DepthProcessor(settings.get('min_depth_m', .25), settings.get('max_depth_m', 3.),
        settings.get('depth_edge_threshold_m', .03), settings.get('depth_noise_floor_m', .003),
        settings.get('depth_noise_scale', .002), settings.get('sample_stride', 8),
        settings.get('max_depth_samples', 256))
    valid, variance, pixels, points, _ = processor.process(metres, depth_sheet, camera)
    fraction = float(np.count_nonzero(valid)/max(1, np.count_nonzero(sheet)))
    return sheet, contours, valid, variance, pixels, points, fraction
