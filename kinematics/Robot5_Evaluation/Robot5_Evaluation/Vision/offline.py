"""Offline fixtures adapted from the station's test_calibration and test_sorter."""
import sys, tempfile, json, math
from pathlib import Path
import numpy as np
import cv2 as cv
import sorter as s

cfg=json.loads((s.ROOT/'station.json').read_text(encoding='utf-8-sig'))
rng=np.random.default_rng(5)
cv.setRNGSeed(5)
out=Path(sys.argv[1])
result={}
# Known camera and 12 generated chessboard views.
K=np.array([[900.,0,640],[0,900.,360],[0,0,1]])
board=(np.indices((7,10)).sum(0)%2*255).astype('uint8').repeat(100,0).repeat(100,1)
world=np.float32([[-100,-70,0],[100,-70,0],[100,70,0],[-100,70,0]])
with tempfile.TemporaryDirectory() as tmp:
    for i in range(12):
        dst=cv.projectPoints(world,np.array([.23*np.sin(i),.36*np.cos(i),.1*np.sin(i*3)]),
            np.array([60.*np.cos(i*2),40.*np.sin(i*2),390.+25*i]),K,None)[0]
        M=cv.getPerspectiveTransform(np.float32([[0,0],[1000,0],[1000,700],[0,700]]),dst)
        cv.imwrite(str(Path(tmp)/f'{i}.png'),cv.warpPerspective(board,M,s.SIZE,borderValue=130))
    kk,d=s.intrinsics(Path(tmp),(9,6),20)
result['camera']=[kk[0,0],kk[1,1],kk[0,2],kk[1,2]]
# Independent distorted plane fixture with one bad training correspondence.
K2=np.array([[840.,0,640],[0,850,360],[0,0,1.]])
D=np.array([-.14,.03,.002,-.001,0.])
xy=np.array([(x,y) for x in (30,100,170,240) for y in (-180,-40,100,220)]
            +[(80,40),(165,-55),(205,145)],float)
uv=cv.projectPoints(np.c_[xy,np.zeros(len(xy))],np.zeros(3),np.array([-135.,-20,545]),K2,D)[0].reshape(-1,2)
uv+=rng.normal(0,.25,uv.shape)
uv[1]+=90
H,_=s.fit(np.c_[uv,xy,np.arange(len(xy))>=16],K2,D)
a=s.undistort(uv,K2,D)
plain=cv.findHomography(a[:16],xy[:16],0)[0]
result['errors']=np.column_stack([np.linalg.norm(s.project(a,h)-xy,axis=1) for h in (plain,H)]).tolist()
# Pure color and shape fixtures, all 16 combinations.
cal=dict(K=K,D=np.zeros(5),H=np.array([[.2,0,32],[0,-.2,12],[0,0,1.]]),
         hull=np.float32([[40,-120],[280,-120],[280,0],[40,0]]))
colors=['RED','GREEN','BLUE','YELLOW']
shapes=['CIRCLE','TRIANGLE','SQUARE','RECTANGLE']
cm=np.zeros((4,5),int)
sm=cm.copy()
for i,bgr in enumerate([(0,0,255),(0,255,0),(255,0,0),(0,255,255)]):
    for j in range(4):
        frame=np.zeros((720,1280,3),np.uint8)
        if j==0:
            cv.circle(frame,(640,360),40,bgr,-1)
        elif j==1:
            cv.fillPoly(frame,[np.int32([[640,320],[605,380],[675,380]])],bgr)
        else:
            w,h=(30,30) if j==2 else (36,20)
            cv.rectangle(frame,(640-w,360-h),(640+w,360+h),bgr,-1)
        details=[]
        s.detect(frame,cal,cfg['min_area'],cfg=cfg,strict=False,details=details)
        obj=details[0] if len(details)==1 else {}
        c=obj.get('color')
        k=obj.get('shape')
        cm[i,colors.index(c) if c in colors else 4]+=1
        sm[j,shapes.index(k) if k in shapes else 4]+=1
result.update(color=cm.tolist(),shape=sm.tolist())
noise=[]
src=('RED',160.,-60.)
dst=('RED',185.,70.)
for i in range(150):
    e=rng.normal(0,.6,(7,2))
    if i%10==0:
        e[-1]+=9
    obs=s.stable([[('RED',160+x,-60+y)] for x,y in e])
    noise.append([np.linalg.norm(e[0]),s.dist(src,obs[0]) if obs else -1,int(i%10==0)])
result['noise']=noise
# No Link object is opened. Use MATLAB planning estimates for two candidates.
class Mock:
    def __init__(self,prices):
        self.prices=prices
        self.moves=0
    def cost(self,task,boxes):
        return self.prices.get(float(task.split()[0]),math.inf)
    def move(self,*args):
        self.moves+=1

costs=json.loads((out/'costs.json').read_text(encoding='utf-8-sig'))
scene=[('RED',x,y) for x,y,t in costs]
choice=s.choose(scene,cfg,Mock({x:t for x,y,t in costs if t>=0}))
result['choice']=scene.index(choice[3])+1 if choice else 0
cases=[]
for end in ([[dst]],[[src],[dst]],[[]],[[src]]*(cfg['retries']+1)):
    snapshots=iter([f for after in end for f in ([src],[src],after)])
    link=Mock({160.:1.})
    try:
        state=int(s.cycle(lambda:next(snapshots),cfg,link))
    except RuntimeError as exc:
        if 'Uncertain result' in str(exc):
            state=-1
        elif 'Retry limit' in str(exc):
            state=-2
        else:
            raise
    cases.append([link.moves,state])
result['cases']=cases
(out/'vision.json').write_text(json.dumps(result,allow_nan=False),encoding='utf-8')
