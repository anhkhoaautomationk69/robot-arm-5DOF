"""Run with python test_sorter.py [path-to-host-test.exe]. No camera/board."""
import sys,subprocess
from sorter import *

cfg=json.loads((ROOT/'station.json').read_text(encoding='utf-8-sig'))
cfg['commissioned']=True
K=np.array([[840.,0,640],[0,850,360],[0,0,1.]])
D=np.array([-.14,.03,.002,-.001,0.])
xy=np.array([(x,y) for x in (30,100,170,240) for y in (-180,-40,100,220)]
            +[(80,40),(165,-55),(205,145)],float)
def pixels(xy):
    return cv.projectPoints(np.c_[xy,np.zeros(len(xy))],np.zeros(3),np.array([-135.,-20,545]),K,D)[0].reshape(-1,2)
uv=pixels(xy)
uv[1]+=90
rows=np.c_[uv,xy,np.arange(len(xy))>=16]
H,hull=fit(rows,K,D)
assert np.linalg.norm(project(undistort(uv[-3:],K,D),H)-xy[-3:],axis=1).max()<.01
cal=dict(K=K,D=D,H=H,hull=hull)
validate(cfg,cal)
bad=rows.copy();bad[-1,2]+=10
try: fit(bad,K,D)
except ValueError: pass
else: raise AssertionError('bad holdout accepted')
def vision(items):
    frames=[]
    for jitter in (-1,0,1,0,0,1,-1):
        frame=np.zeros((720,1280,3),np.uint8)
        for c,x,y in items:
            u,v=np.rint(pixels(np.array([[x,y]]))[0]).astype(int)
            cv.circle(frame,(int(u+jitter),int(v)),25,dict(RED=(0,0,255),BLUE=(255,0,0),GREEN=(0,255,0),YELLOW=(0,255,255))[c],-1)
        frames.append(detect(frame,cal,cfg['min_area']))
    return stable(frames)
src=('RED',160,-60)
dst=('RED',185,70)
blue=('BLUE',130,-125)
before=vision([src])
after=vision([dst])
assert same(before,[src]) and same(after,[dst])
assert len(vision([src,blue,('GREEN',100,120),('YELLOW',200,160)]))==4
assert stable([before]*6+[[]]) is None
assert verify(before,[],before[0],dst)=='uncertain'
assert verify(before,after,before[0],dst)=='success'
class Fake:
    count=0
    def cost(self,task,boxes):return 8 if '185.00 70.00' in task else 4
    def move(self,*args):self.count+=1
f=Fake()
assert choose(vision([src,blue]),cfg,f)[3][0]=='BLUE'
assert choose(vision([src,dst]),cfg,f) is None
assert cycle(iter([before,before,before,before,before,after]).__next__,cfg,f) and f.count==2
f=Fake()
try:cycle(lambda:before,cfg,f)
except RuntimeError as e:assert 'limit' in str(e) and f.count==2
else:raise AssertionError()
# Two old centres cannot be matched to one new detection.
refs=[('RED',130.,-60.),('RED',135.2,-60.)]
shift=[('RED',132.6,-60.),('RED',180.,-60.)]
assert stable([refs]*7) and stable([shift]*7)
assert not same(refs,shift) and not same(shift,refs)
assert same(refs,refs[::-1]) and same([],[])
assert verify(refs,shift,refs[0],dst)=='uncertain'
f=Fake()
try:
    cycle(iter([refs,shift]).__next__,cfg,f)
except ValueError as e:
    assert 'Scene changed' in str(e) and f.count==0
else:
    raise AssertionError('Shared detection accepted before motion')
print('PASS one-to-one scene matching and pre-motion cancellation')
print('PASS RANSAC, holdout, HSV, stability, ranking, occupancy, verification, retry cap')
if len(sys.argv)>1:
    class Host(Link):
        def __init__(self):
            self.proc=subprocess.Popen([sys.argv[1],'sim'],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
            self.preview=None
            self.dev=self
            while True:
                msg=self.readline()
                if not msg: raise RuntimeError('Simulator did not start')
                if msg.strip()==b'SIM_READY':break
        def write(self,data):
            self.proc.stdin.write(data)
            self.proc.stdin.flush()
        def readline(self):
            return self.proc.stdout.readline()
    f=Host()
    try:
        f.ask('A','OK servo')
        assert cycle(iter([before,before,after]).__next__,cfg,f)
        assert choose(before,dict(cfg,boxes=[[150,-70,65,170,-50,95]]),f) is None
        assert choose(vision([src,blue]),cfg,f)
        print('PASS Python -> firmware EST / BOX / O -> DONE -> verification')
    finally:
        f.proc.stdin.close()
        f.proc.wait(timeout=3)
