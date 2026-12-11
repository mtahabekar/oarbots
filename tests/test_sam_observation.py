"""SAM observation contracts: preserve RGB evidence without depth and reject mismatched/stale captures."""
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts/hw'))
from sam_observation_core import evidence, _evidence, SparseDepthWorkspace
from fabric_perception.core import Camera,DepthWorkspace

SETTINGS = dict(glove_hsv_lower=[90,120,40], glove_hsv_upper=[99,255,255],
                min_component_area=10, max_boundary_points=120, sample_stride=4)


def scene():
    bgr=np.full((120,160,3),120,np.uint8)
    mask=np.zeros((120,160),np.uint8);mask[20:100,20:140]=255
    camera=Camera(160,120,[120,0,80,0,120,60,0,0,1],[])
    return bgr,mask,camera


def test_missing_depth_keeps_observed_rgb_boundary():
    bgr,mask,camera=scene()
    sheet,contours,valid,_,pixels,_,fraction=evidence(bgr,mask,np.zeros(mask.shape,np.float32),camera,SETTINGS)
    assert np.array_equal(sheet,mask)
    assert contours and all(np.all(weights==.5) for _,weights,_ in contours)
    assert not valid.any() and len(pixels)==0 and fraction==0


def test_depth_holes_and_workspace_do_not_create_silhouette_edges():
    bgr,mask,camera=scene();depth=np.full(mask.shape,.9,np.float32);depth[40:80,60:100]=0
    raw=depth.copy();roi=np.zeros(mask.shape,np.uint8);roi[:,:110]=255
    _,contours,valid,_,pixels,points,fraction=evidence(bgr,mask,depth,camera,SETTINGS,roi)
    reference=evidence(bgr,mask,depth,camera,SETTINGS)[1]
    assert all(np.array_equal(a[0],b[0]) and np.array_equal(a[1],b[1]) for a,b in zip(contours,reference))
    assert not valid[40:80,60:100].any() and not valid[:,110:].any()
    assert len(points)>0 and all(depth[y,x]>0 and x<110 for x,y in pixels)
    assert np.allclose(points[:,2],[depth[y,x] for x,y in pixels])
    assert np.array_equal(depth,raw) and 0<fraction<1


def test_glove_cut_does_not_claim_a_material_boundary():
    bgr,mask,camera=scene()
    teal=cv2.cvtColor(np.uint8([[[95,220,180]]]),cv2.COLOR_HSV2BGR)[0,0]
    bgr[10:45,60:90]=teal
    sheet,contours,*_=evidence(bgr,mask,np.zeros(mask.shape,np.float32),camera,SETTINGS)
    assert not sheet[20:45,60:90].any()
    weights=np.concatenate([w for _,w,_ in contours])
    assert np.any(weights==0) and np.any(weights==.5)


def test_lossless_raw_glove_transport_preserves_all_observation_evidence():
    bgr,mask,camera=scene();depth=np.full(mask.shape,.9,np.float32);depth[45:70,70:90]=0
    bgr[10:45,60:90]=cv2.cvtColor(np.uint8([[[95,220,180]]]),cv2.COLOR_HSV2BGR)[0,0]
    glove=cv2.inRange(cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV),tuple(SETTINGS['glove_hsv_lower']),tuple(SETTINGS['glove_hsv_upper']))
    transported=cv2.imdecode(cv2.imencode('.png',glove)[1],cv2.IMREAD_UNCHANGED)
    raw=evidence(bgr,mask,depth,camera,SETTINGS)
    compact=evidence(None,mask,depth,camera,SETTINGS,glove_mask=transported)
    for index in (0,2,3,4,5):assert np.array_equal(raw[index],compact[index])
    assert raw[6]==compact[6]
    assert len(raw[1])==len(compact[1])
    for a,b in zip(raw[1],compact[1]):
        assert np.array_equal(a[0],b[0]) and np.array_equal(a[1],b[1]) and a[2]==b[2]


def test_sparse_workspace_matches_raw_geometric_gate():
    _,mask,camera=scene();depth=np.full(mask.shape,.9,np.float32);depth[45:55,70:90]=0
    box=[-.3,-.4,.5,.2,.4,1.2];transform=(np.eye(3),np.zeros(3))
    fast=SparseDepthWorkspace(box=box).mask(depth,mask,camera,transform)
    full=DepthWorkspace(box=box).mask(depth,camera,transform)
    assert np.array_equal(fast>0,(full>0)&(mask>0))
    assert not fast[45:55,70:90].any()


def test_bounded_image_work_preserves_raw_pixel_geometry_and_samples():
    bgr=np.full((480,640,3),120,np.uint8)
    mask=np.zeros((480,640),np.uint8);mask[130:380,200:520]=255;mask[240:260,300:340]=0
    depth=np.full(mask.shape,.9,np.float32);depth[210:240,300:350]=0
    camera=Camera(640,480,[400,0,320,0,400,240,0,0,1],[.01,-.01,.001,-.001,0])
    small=evidence(bgr,mask,depth,camera,SETTINGS)
    full=_evidence(bgr,mask,depth,camera,SETTINGS)
    assert np.array_equal(small[0],full[0]) and np.array_equal(small[2],full[2])
    assert np.array_equal(small[4],full[4]) and np.allclose(small[5],full[5],atol=1e-12)
    assert small[6]==full[6]
    assert len(small[1])==len(full[1])
    for a,b in zip(small[1],full[1]):
        assert np.array_equal(a[0],b[0]) and np.array_equal(a[1],b[1]) and a[2]==b[2]


@pytest.mark.parametrize('change',['geometry','nonbinary'])
def test_invalid_mask_rejected(change):
    bgr,mask,camera=scene()
    if change=='geometry':mask=mask[:-1]
    else:mask[50,50]=127
    with pytest.raises(ValueError):evidence(bgr,mask,np.zeros((120,160),np.float32),camera,SETTINGS)


@pytest.mark.parametrize('rgb_source',['raw','relay','glove-mask'])
def test_exact_capture_and_freshness_contract(tmp_path,rgb_source):
    import json
    import rclpy
    import yaml
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo,CompressedImage
    from sam_observation import Adapter
    (tmp_path/'perception_overhead.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':SETTINGS}}))
    (tmp_path/'perception_workspace.yaml').write_text('{}')
    rclpy.init()
    node=Adapter(SimpleNamespace(camera='overhead',cell_dir=tmp_path,out=tmp_path/'observations.jsonl',
                                 max_age=.25,checkpoint_sha256='test',rgb_source=rgb_source))
    try:
        bgr,mask,_=scene();stamp=node.get_clock().now().to_msg();bridge=CvBridge()
        rgb=bridge.cv2_to_imgmsg(bgr,'bgr8');depth=bridge.cv2_to_imgmsg(np.zeros(mask.shape,np.uint16),'16UC1')
        for m in (rgb,depth):m.header.stamp=stamp;m.header.frame_id='optical'
        if rgb_source=='relay':
            rgb=CompressedImage(header=rgb.header,format='jpeg',data=cv2.imencode('.jpg',bgr)[1].tobytes())
        elif rgb_source=='glove-mask':
            glove=cv2.inRange(cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV),tuple(SETTINGS['glove_hsv_lower']),tuple(SETTINGS['glove_hsv_upper']))
            rgb=CompressedImage(header=rgb.header,format='png',data=cv2.imencode('.png',glove)[1].tobytes())
        node.calibration(CameraInfo(header=rgb.header,width=160,height=120,k=[120.,0.,80.,0.,120.,60.,0.,0.,1.]))
        png=cv2.imencode('.png',mask)[1].tobytes()
        message=CompressedImage(header=rgb.header,format='png',data=png)
        node.capture(rgb,depth);node.mask(message)
        assert node.counts['published']==1
        row=json.loads((tmp_path/'observations.jsonl').read_text())
        assert row['depth_samples']==0 and row['boundary_points']>0
        node.mask(message);assert node.counts['stale_duplicate_future']==1
        # A fresh but unmatched stamp must wait rather than borrow depth from another capture.
        unmatched=CompressedImage(header=type(rgb.header)(stamp=node.get_clock().now().to_msg(),frame_id='optical'),format='png',data=png)
        node.mask(unmatched);assert node.counts['published']==1 and node.pending
        stale=CompressedImage(header=type(rgb.header)(frame_id='optical'),format='png',data=png)
        node.mask(stale);assert node.counts['stale_duplicate_future']==2
    finally:
        node.log.close();node.rejected.close();node.destroy_node();rclpy.try_shutdown()


def test_requested_glove_channel_matches_depth_and_preserves_holes(tmp_path):
    """Exercise the real relay/adapter protocol on synthetic captures, without a model or lab graph."""
    import json,subprocess,time
    import rclpy,yaml
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo,CompressedImage,Image
    from std_msgs.msg import Header
    from fabric_state_msgs.msg import FabricObservations
    from sam_observation import Adapter
    (tmp_path/'perception_overhead.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':SETTINGS}}))
    (tmp_path/'perception_workspace.yaml').write_text('{}')
    rclpy.init()
    node=Adapter(SimpleNamespace(camera='overhead',cell_dir=tmp_path,out=tmp_path/'output.jsonl',
        max_age=.35,checkpoint_sha256='synthetic_transport',rgb_source='glove-mask'))
    relay=subprocess.Popen([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/hw/sam_rgb_relay.py'),
        '--camera','overhead','--seconds','12','--cell-dir',str(tmp_path)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    received=[];selected=set();pending=[];last=[0.];sent=[0]
    bridge=CvBridge();bgr,mask,_=scene();depth=np.full(mask.shape,1000,np.uint16);depth[45:55,70:90]=0
    bgr[10:40,60:90]=cv2.cvtColor(np.uint8([[[95,220,180]]]),cv2.COLOR_HSV2BGR)[0,0]
    png=cv2.imencode('.png',mask)[1].tobytes()
    rgb_pub=node.create_publisher(Image,'/nuc/rgb/image_raw',node.qos)
    depth_pub=node.create_publisher(Image,'/nuc/depth_to_rgb/image_raw',node.qos)
    info_pub=node.create_publisher(CameraInfo,'/nuc/rgb/camera_info',node.qos)
    request=node.create_publisher(Header,'/fabric/sam_shadow/overhead/requested_capture',10)
    masks=node.create_publisher(CompressedImage,'/fabric/sam_shadow/overhead/mask/compressed',node.qos)
    def jpeg(m):
        if time.monotonic()-last[0]<.2:return
        last[0]=time.monotonic();selected.add((m.header.stamp.sec,m.header.stamp.nanosec))
        request.publish(m.header);pending.append((time.monotonic()+.06,m.header))
    sub=node.create_subscription(CompressedImage,'/fabric/sam_shadow/overhead/rgb/compressed',jpeg,node.qos)
    outputs=node.create_subscription(FabricObservations,'/fabric/sam_shadow/overhead/observations',received.append,node.qos)
    def emit():
        header=Header(stamp=node.get_clock().now().to_msg(),frame_id='synthetic_optical')
        info_pub.publish(CameraInfo(header=header,width=160,height=120,k=[120.,0.,80.,0.,120.,60.,0.,0.,1.]))
        rgb=bridge.cv2_to_imgmsg(bgr,'bgr8');rgb.header=header;rgb_pub.publish(rgb)
        d=bridge.cv2_to_imgmsg(depth,'16UC1');d.header=header;depth_pub.publish(d);sent[0]+=1
    timer=node.create_timer(1/15,emit)
    try:
        end=time.monotonic()+8
        while time.monotonic()<end and len(received)<8:
            rclpy.spin_once(node,timeout_sec=.01)
            for due,header in list(pending):
                if time.monotonic()>=due:
                    masks.publish(CompressedImage(header=header,format='png',data=png));pending.remove((due,header))
        assert len(received)>=8,(len(received),dict(node.counts))
        assert len(selected)<sent[0]/2
        for m in received:
            assert (m.header.stamp.sec,m.header.stamp.nanosec) in selected
            assert m.header.stamp==m.depth_stamp
            assert m.depth and all(d.position.z==1. for d in m.depth)
            assert all(not (70<=d.u<90 and 45<=d.v<55) for d in m.depth)
            assert any(w==0 for b in m.boundaries for w in b.confidence)
    finally:
        relay.terminate();log=relay.communicate(timeout=5)[0]
        node.log.close();node.rejected.close();node.destroy_node();rclpy.try_shutdown()
        (tmp_path/'relay.log').write_text(log)
