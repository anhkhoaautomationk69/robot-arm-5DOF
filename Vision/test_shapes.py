"""Synthetic tests. No camera, serial connection or motor commands."""
import json
import cv2 as cv
import numpy as np
from sorter import detect,stable,choose,ROOT

cfg=json.loads((ROOT/'station.json').read_text(encoding='utf-8-sig'))
cfg.update(pick_rect=[120,-130,200,0],pick_z=80,object_top=90,boxes=[],jaw_offset_deg=None,max_cross_error_mm=None,robot_zone=None,  # synthetic test layout
           bins=dict(RED=[[185,70,80]],GREEN=[[145,105,80]],BLUE=[[110,150,80]],YELLOW=[[75,185,80]]))
cfg.pop('reach',None);cfg.pop('max_tilt_deg',None)
cube_cfg=cfg
cfg=dict(cfg,cube20=False,object_radius=10,grip=cfg['grip'].copy())
cfg['grip']['RED']=16  # synthetic fixture only
K=np.array([[900.,0,640],[0,900.,360],[0,0,1]])
cal=dict(K=K,D=np.zeros(5),H=np.array([[.2,0,32],[0,-.2,12],[0,0,1.]]),
         hull=np.float32([[40,-120],[280,-120],[280,0],[40,0]]))
def image(kind):
    frame=np.zeros((720,1280,3),np.uint8)
    red=(0,0,255)
    if kind=='circle':
        cv.circle(frame,(640,360),40,red,-1)
    elif kind=='triangle':
        cv.fillPoly(frame,[np.int32([[640,320],[605,380],[675,380]])],red)
    elif kind=='unknown':
        cv.fillPoly(frame,[np.int32([[590,320],[690,320],[660,400],[620,400]])],red)
    else:
        w,h=kind
        cv.rectangle(frame,(640-w,360-h),(640+w,360+h),red,-1)
    return frame

def run(frame,c=cal,strict=True):
    d=[]
    items=detect(frame,c,700,cfg=cfg,strict=strict,details=d)
    assert len(d)==1
    return items,d[0]

for shape,kind in [('CIRCLE','circle'),('TRIANGLE','triangle'),('UNKNOWN','unknown'),
                   ('SQUARE',(30,30)),('RECTANGLE',(36,20))]:
    scene,obj=run(image(kind),strict=False)
    assert obj['shape']==shape,(shape,obj)
    expected=[160,-60+8/7] if kind=='unknown' else [160,-60]
    assert np.linalg.norm(np.array(scene[0][1:])-expected)<.15, obj
    if shape=='RECTANGLE':
        assert abs(obj['width']-8)<.01 and abs(obj['length']-14.4)<.01
scene,obj=run(image('circle'))
assert obj['unit']=='mm' and abs(obj['diameter']-16)<.5
assert obj['z_config']==cfg['object_top']
assert scene is None and obj['status']=='TOO SMALL'
larger=image('circle')
cv.circle(larger,(640,360),45,(0,0,255),-1)
scene,obj=run(larger)
assert scene and stable([scene]*7)
class Stub:
    def cost(self,task,boxes): return 2
task=choose(scene,cfg,Stub())[1].split()
assert float(task[2])==cfg['pick_z'] and float(task[3])==0
assert run(image((74,74)))[1]['status']=='TOO WIDE'
assert run(image((60,60)))[0] is None
assert run(image((70,20)))[1]['status']=='CHECK RADIUS'
assert run(image('circle'),dict(cal,hull=np.float32([[155,-120],[280,-120],[280,0],[155,0]])))[0] is None
scene,obj=run(image('circle'),None,False)
assert scene==[] and obj['unit']=='px' and obj['z_config'] is None
# Nonuniform perspective: a trapezoid in the image is a square on the plane.
pix=np.float32([[589,310],[690,310],[725,420],[554,420]])
xy=np.float32([[154,-54],[166,-54],[166,-66],[154,-66]])
frame=np.zeros((720,1280,3),np.uint8)
cv.fillPoly(frame,[pix.astype(np.int32)],(255,0,0))
scene,obj=run(frame,dict(cal,H=cv.getPerspectiveTransform(pix,xy)),strict=False)
assert obj['shape']=='SQUARE' and abs(obj['width']-12)<.4
assert scene[0][0]=='BLUE' and np.linalg.norm(np.array(scene[0][1:])-[160,-60])<.2
print('PASS shapes, colour, calibrated size and centroid, XYZ, guard conditions, perspective')

# 20 mm cube. Jaw alignment fixture is synthetic, not real calibration.
import math
cfg=cube_cfg
assert run(image((50,50)))[0] is None
cfg['jaw_offset_deg']=math.degrees(math.asin(15.000030895/math.hypot(160,60))-math.atan2(-60,160))
cfg['max_cross_error_mm']=.10
scene,obj=run(image((50,50)))
assert scene and obj['status']=='',obj
assert choose(scene,cfg,Stub())[1].endswith(' 4.00')
cfg['jaw_offset_deg']+=2
assert run(image((50,50)))[1]['status']==''
cfg['jaw_offset_deg']+=38
assert run(image((50,50)))[1]['status'].startswith('ROTATE')
assert run(image('circle'))[0] is None
print('PASS cube20 jaw limit, missing alignment, aligned and rotated samples')
