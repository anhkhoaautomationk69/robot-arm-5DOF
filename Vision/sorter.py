"""Fixed webcam, one common observation plane. Preview is the default."""
import argparse
import csv
import json
import math
import time
from pathlib import Path
import cv2 as cv
import numpy as np
import serial

ROOT = Path(__file__).resolve().parent
HSV = dict(RED=[(0,10,100,70),(170,179,100,70)], BLUE=[(90,135,70,50)],
           GREEN=[(36,85,60,50)], YELLOW=[(18,35,80,80)])
SIZE = (1280,720)

def require(test, message):
    if not test:
        raise ValueError(message)

def intrinsics(folder, grid, square):
    obj = np.zeros((grid[0]*grid[1],3),np.float32)
    obj[:,:2] = np.mgrid[:grid[0],:grid[1]].T.reshape(-1,2)*square
    corners = []
    for f in sorted(Path(folder).iterdir()):
        im = cv.imread(str(f),cv.IMREAD_GRAYSCALE)
        if im is None or im.shape[::-1] != SIZE:
            continue
        ok, pts = cv.findChessboardCornersSB(im,grid)
        if ok:
            corners.append(pts)
    require(len(corners)>=10,'Need >=10 valid 1280x720 chessboard views')
    rms,K,D,_,_ = cv.calibrateCamera([obj]*len(corners),corners,SIZE,None,None)
    require(np.isfinite(K).all() and np.isfinite(D).all() and rms<=1,'Poor camera calibration')
    print('Views',len(corners),'RMS px',rms)
    return K,D

def undistort(uv,K,D):
    return cv.undistortPoints(np.asarray(uv,np.float64).reshape(-1,1,2),K,D,P=K).reshape(-1,2)

def project(uv,H):
    d = np.column_stack((uv,np.ones(len(uv)))) @ H.T
    require(np.isfinite(d).all() and np.all(abs(d[:,2])>1e-8),'Invalid projection')
    return d[:,:2]/d[:,2,None]

def fit(rows,K,D):
    a=np.asarray(rows,float)
    require(a.ndim==2 and a.shape[1]==5 and np.isfinite(a).all(),'CSV: u,v,x,y,holdout')
    uv=undistort(a[:,:2],K,D)
    xy=a[:,2:4]
    train=a[:,4]==0
    require(train.sum()>=9 and (~train).sum()>=3,'Need 9+ fit and 3+ validation points')
    for pts in (uv,xy):
        delta=np.linalg.norm(pts[:,None]-pts[None,:],axis=2)
        np.fill_diagonal(delta,np.inf)
        require(delta.min()>1.,'Duplicate calibration or validation points')
    H,m=cv.findHomography(uv[train],xy[train],cv.RANSAC,2.0)
    require(H is not None and m.sum()>=max(8,0.75*train.sum()),'Too few inliers')
    err=np.linalg.norm(project(uv,H)-xy,axis=1)
    hull=cv.convexHull(xy[train][m.ravel()==1].astype('f'))
    require(cv.contourArea(hull)>1000 and err[~train].max()<=3,'Check independent points or spread')
    print('Inliers',int(m.sum()),'validation max mm',err[~train].max())
    return H,hull

# Board-only setup. The chessboard lies on the stand at a known robot position,
# so one sheet gives lens distortion AND the robot frame. Its 3-D pose lets the
# homography be computed for the cube tops, 20 mm above the sheet.
def board_points(board,grid,square):
    """Candidate robot XYZ lists in detector order. Long side along robot Y."""
    nx,ny=grid
    cx,cy=board['center']
    out=[]
    for sign in (1,-1):          # the two 180 degree readings of the same sheet
        pts=[[cx+sign*(ny-1-2*r)*square/2, cy+sign*(nx-1-2*c)*square/2, board['z']]
             for r in range(ny) for c in range(nx)]
        out.append(np.array(pts,np.float64))
    return out

def order_corners(corners,grid):
    """Row-major order that runs the same way round as seen from above."""
    p=corners.reshape(grid[1],grid[0],2)
    u=p[0,-1]-p[0,0]
    v=p[-1,0]-p[0,0]
    # X forward / Y left seen from above: +col=-Y, +row=-X is clockwise in image
    if u[0]*v[1]-u[1]*v[0]<0:
        p=p[:,::-1]
    return p.reshape(-1,1,2).astype(np.float64)

def board_pose(corners,pts,K,D):
    ok,rv,tv=cv.solvePnP(pts,corners,K,D,flags=cv.SOLVEPNP_ITERATIVE)
    require(ok,'Board pose failed')
    proj,_=cv.projectPoints(pts,rv,tv,K,D)
    rms=float(np.sqrt(np.mean(np.sum((proj-corners)**2,axis=2))))
    return rv,tv,rms

def plane_homography(rv,tv,K,z):
    R=cv.Rodrigues(rv)[0]
    M=K@np.column_stack((R[:,0],R[:,1],R[:,2]*z+tv.ravel()))
    H=np.linalg.inv(M)
    return H/H[2,2]

def visible_hull(H,K,D,area):
    """Workspace rectangle clipped to what the camera really sees."""
    w,h=SIZE
    edge=[(x,0) for x in range(0,w,80)]+[(w-1,y) for y in range(0,h,80)]
    edge+=[(x,h-1) for x in range(w-1,0,-80)]+[(0,y) for y in range(h-1,0,-80)]
    seen=cv.convexHull(project(undistort(edge,K,D),H).astype(np.float32))
    x,y,X,Y=area
    rect=np.array([[x,y],[X,y],[X,Y],[x,Y]],np.float32).reshape(-1,1,2)
    size,poly=cv.intersectConvexConvex(rect,seen)
    require(size>1000 and poly is not None,'Camera does not see the stand')
    return cv.convexHull(poly.astype(np.float32))

def locate_board(frame,grid):
    gray=cv.cvtColor(frame,cv.COLOR_BGR2GRAY)
    ok,c=cv.findChessboardCornersSB(gray,grid)
    return order_corners(c,grid) if ok else None

# Adapted from camera_detect_color_shape_xyz.py. Colour selects the bin.
KERNEL = np.ones((3,3),np.uint8)
INK = {'RED':(65,85,255),'BLUE':(255,170,65),'GREEN':(70,240,95),'YELLOW':(30,225,255)}
GAP_HOME_MM = 20.4   # robot_kin.h GAP_HOME, g = 0
G_OPEN_DEG = -35.0   # robot_config.h G_OPEN
GRIP_LIMIT_DEG = 6.0 # robot_config.h J5_CUBE_LIMIT_DEG

def grip_gap(angle):
    # Same rack geometry as rk_gap(), with the two-decimal serial command.
    return GAP_HOME_MM - 12.0*math.radians(float(f'{angle:.2f}'))

GAP_OPEN_MM = grip_gap(G_OPEN_DEG)   # 27.73 mm at pick

def cube20_status(item,cfg):
    # J4 roll command is zero. Offset measured between jaw closing axis and
    # base yaw, in the XY plane at pick height. Use 20 mm even if undersized
    # by segmentation. Require positive clearance on BOTH sides.
    if item['shape']!='SQUARE' or min(item['length'],item['width'])<18.5 or item['length']>21.8:
        return 'CHECK CUBE20'
    offset=cfg.get('jaw_offset_deg')
    err=cfg.get('max_cross_error_mm')
    if offset is None or err is None:
        return 'CHECK JAW ALIGNMENT'
    x,y=item['x'],item['y']
    radius=math.hypot(x,y)
    if radius<=15.000030895:
        return 'CHECK JAW ALIGNMENT'
    yaw=math.atan2(y,x)-math.asin(15.000030895/radius)
    delta=math.radians(item['edge_deg']-offset)-yaw
    span=max(20.,item['length'])*(abs(math.cos(delta))+abs(math.sin(delta)))
    if span+2*err<GAP_OPEN_MM:
        return ''
    turn=(math.degrees(delta)+45)%90-45     # + = part is counter-clockwise of the jaws
    return f"ROTATE {abs(turn):.0f} {'CW' if turn>0 else 'CCW'}"

def near_slot(cfg,x,y,limit=30):
    return any(math.dist((x,y),b[:2])<limit for bs in cfg['bins'].values() for b in bs)

def reachable(cfg,x,y):
    if 'reach' not in cfg:
        return True
    lo,hi,ang=cfg['reach']
    return lo<=math.hypot(x,y)<=hi and abs(math.degrees(math.atan2(y,x)))<=ang

def tool_pitch(x,y,z):
    """Gripper tilt in degrees from the firmware geometry (robot_kin.h)."""
    r=math.sqrt(max(0.,x*x+y*y-225.))
    h=z-119.65
    l=math.hypot(178.2548,.81317)
    c=max(-1.,min(1.,(r*r+h*h-110.0007**2-l*l)/(2*110.0007*l)))
    s=-math.sqrt(1-c*c)
    upper=math.atan2(h,r)-math.atan2(l*s,110.0007+l*c)
    return math.degrees(upper+math.atan2(s,c)-math.atan2(.81317,178.2548))

def is_source(cfg,x,y):
    """Pick anything the camera sees in reach, except parts on place points."""
    lo,bot,hi,top=cfg['pick_rect']
    return lo<=x<=hi and bot<=y<=top and reachable(cfg,x,y) and not near_slot(cfg,x,y)

def classify_shape(contour):
    perimeter = cv.arcLength(contour,True)
    area = cv.contourArea(contour)
    if perimeter <= 0 or area <= 0:
        return 'UNKNOWN'
    poly = cv.approxPolyDP(contour,0.025*perimeter,True)
    if len(poly)==3:
        return 'TRIANGLE'
    if len(poly)==4 and cv.isContourConvex(poly):
        w,h = cv.minAreaRect(poly)[1]
        # Do not label every trapezoid as a rectangle.
        if min(w,h)>0 and cv.contourArea(poly) >= .90*w*h:
            return 'SQUARE' if max(w,h)/min(w,h)<=1.15 else 'RECTANGLE'
    if len(poly)>=7 and 4*math.pi*area/perimeter**2 >= .8:
        w,h=cv.minAreaRect(contour)[1]
        if min(w,h)>0 and max(w,h)/min(w,h)<=1.15:
            return 'CIRCLE'
    return 'UNKNOWN'

def measure(contour,cal):
    # Correct lens distortion BEFORE mapping the whole boundary to the plane.
    c=contour.astype(np.float32)
    if cal is not None:
        uv=undistort(c,cal['K'],cal['D'])
        c=project(uv,cal['H']).astype(np.float32).reshape(-1,1,2)
    m=cv.moments(c)
    if m['m00']<=1e-8:
        return None
    x,y=m['m10']/m['m00'],m['m01']/m['m00']
    (_,sides,angle)=cv.minAreaRect(c)
    radius=float(np.linalg.norm(c[:,0,:]-[x,y],axis=1).max())
    shape=classify_shape(c)
    if cal is not None and 'C' in cal:
        # Off-axis, the camera also sees the side faces. In the top plane they
        # stretch the outline towards the point under the camera by vector e.
        cx,cy,cz=cal['C']
        top,height=cal['top']
        k=height/(cz-top+height)           # share of the offset
        nadir=np.array([cx,cy])
        centre=nadir+(np.array([x,y])-nadir)/(1-k/2)
        e=(centre-nadir)*k
        a=math.radians(angle)
        sides=(sides[0]-abs(e@[math.cos(a),math.sin(a)]),sides[1]-abs(e@[-math.sin(a),math.cos(a)]))
        x,y=map(float,centre)
        radius-=float(np.linalg.norm(e))/2
        solid=cv.contourArea(cv.convexHull(c))
        corners=len(cv.approxPolyDP(cv.convexHull(c),.04*cv.arcLength(c,True),True))
        if shape in ('RECTANGLE','UNKNOWN') and 4<=corners<=6 and m['m00']>.93*solid and \
                min(sides)>0 and max(sides)/min(sides)<=1.15 and m['m00']>.88*(min(sides)**2):
            shape='SQUARE'
    length,width=sorted(map(float,sides),reverse=True)
    return dict(edge_deg=float(angle),shape=shape,x=x,y=y,length=length,width=width,
                area=m['m00'],diameter=2*math.sqrt(m['m00']/math.pi),radius=radius,
                unit='mm' if cal is not None else 'px')

def detect(frame,cal,area,*,cfg=None,strict=False,masks=False,details=None):
    require(frame.shape[:2][::-1]==SIZE,'Resolution changed')
    if strict:
        require(cal is not None and cfg is not None,'Missing calibration or station')
    hsv=cv.cvtColor(frame,cv.COLOR_BGR2HSV)
    found=[]
    blocked=False
    for color,bands in HSV.items():
        mask=np.zeros(frame.shape[:2],np.uint8)
        for low,high,s,v in bands:
            mask |= cv.inRange(hsv,(low,s,v),(high,255,255))
        for op in (cv.MORPH_OPEN,cv.MORPH_CLOSE):
            mask=cv.morphologyEx(mask,op,KERNEL)
        if masks:
            cv.imshow(color+' mask',mask)
        for c in cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0]:
            if cv.contourArea(c)<area:
                continue
            item=measure(c,cal)
            if item is None:
                blocked=True
                continue
            x,y=item['x'],item['y']
            zone=cfg.get('robot_zone') if cfg is not None and cal is not None else None
            if zone and zone[0]<=x<=zone[2] and zone[1]<=y<=zone[3]:
                continue  # arm parked at Home, e.g. a blue servo case
            u,v,w,h=cv.boundingRect(c)
            status=''
            if cal is not None:
                margin=cv.pointPolygonTest(cal['hull'],(x,y),True)
                if margin < -item['radius']:
                    status='OUTSIDE'
                elif margin<item['radius'] or u==0 or v==0 or u+w>=SIZE[0] or v+h>=SIZE[1]:
                    status='EDGE'
                elif cfg is not None:
                    source=is_source(cfg,x,y)
                    if source and item['width']>=GAP_OPEN_MM:
                        status='TOO WIDE'
                    elif item['radius']>cfg['object_radius']:
                        status='CHECK RADIUS'
                    elif cfg.get('cube20') and source:
                        status=cube20_status(item,cfg)
                    elif (source and color in cfg['grip']
                          and 2*item['radius']<=grip_gap(cfg['grip'][color])):
                        # Even the maximum span cannot bridge the commanded gap.
                        status='TOO SMALL'
                if status not in ('OUTSIDE','EDGE'):
                    found.append((color,x,y))
                if status and status!='OUTSIDE' and not status.startswith('ROTATE'):
                    blocked=True
            z=cfg['object_top'] if cfg is not None and cal is not None else None
            item.update(color=color,status=status,z_config=z)
            if details is not None:
                details.append(item)
            size=(f"D={item['diameter']:.1f}" if item['shape']=='CIRCLE'
                  else f"{item['length']:.1f} x {item['width']:.1f}")
            pos=f"XY {x:.1f}, {y:.1f} {item['unit']}"
            if z is not None:
                pos+=f'  Zcfg {z:g}'
            if status in ('OUTSIDE','EDGE'):
                pos='Outside valid measurement region'
            else:
                pos+=f"  |  {size} {item['unit']}"
            lines=[f"{color}  {item['shape']}  {status}",pos]
            cv.drawContours(frame,[c],-1,INK[color],2)
            m=cv.moments(c)
            cv.circle(frame,(round(m['m10']/m['m00']),round(m['m01']/m['m00'])),3,(255,255,255),-1)
            text_w=max(cv.getTextSize(t,cv.FONT_HERSHEY_SIMPLEX,.48,1)[0][0] for t in lines)
            left=max(2,min(u,SIZE[0]-text_w-10))
            base=v-26 if v>=83 else min(v+h+18,SIZE[1]-24)
            for i,t in enumerate(lines):
                point=(left,base+i*19)
                cv.putText(frame,t,point,cv.FONT_HERSHEY_SIMPLEX,.48,(0,0,0),3,cv.LINE_AA)
                cv.putText(frame,t,point,cv.FONT_HERSHEY_SIMPLEX,.48,INK[color] if not i else (255,255,255),1,cv.LINE_AA)
    # Never discard an uncertain object and then plan through the space it occupies.
    return None if strict and blocked else found

def scan_cameras():
    for index in range(6):
        cam=cv.VideoCapture(index)
        try:
            if cam.isOpened():
                ok,frame=cam.read()
                if ok:
                    print(f'Camera {index}: {frame.shape[1]} x {frame.shape[0]}')
        finally:
            cam.release()


def dist(a,b):
    return math.dist(a[1:3],b[1:3])

def match_scene(refs,frame,tolerance):
    """One unique candidate for each reference and no shared detections."""
    if len(refs)!=len(frame):
        return None
    ordered=[]
    used=set()
    for ref in refs:
        candidates=[i for i,p in enumerate(frame)
                    if p[0]==ref[0] and dist(p,ref)<tolerance]
        if len(candidates)!=1 or candidates[0] in used:
            return None
        used.add(candidates[0])
        ordered.append(frame[candidates[0]])
    return ordered

def stable(frames,tolerance=2.5):
    if len(frames)<7:
        return None
    refs=frames[0]
    ordered=[match_scene(refs,frame,5) for frame in frames]
    if any(frame is None for frame in ordered):
        return None
    result=[]
    for ref,track in zip(refs,zip(*ordered)):
        xy=np.array([p[1:3] for p in track])
        mid=np.median(xy,axis=0)
        if np.linalg.norm(xy-mid,axis=1).max()>tolerance:
            return None
        result.append((ref[0],*map(float,mid)))
    return result

def same(a,b):
    return match_scene(a,b,3) is not None

def verify(before,after,src,dst):
    rest=before.copy()
    rest.remove(src)
    near=[p for p in after if dist(p,dst)<10]
    if len(near)==1 and near[0][0]==src[0] and not any(dist(p,src)<12 for p in after):
        remaining=after.copy()
        remaining.remove(near[0])
        if same(rest,remaining):
            return 'success'
    if same(before,after) and not near:
        return 'part still at source'
    return 'uncertain'

def args_line(values):
    return ' '.join(f'{x:.2f}' for x in values)

def check_stop():
    if cv.waitKey(1)&255 in (27,ord('q')):
        raise InterruptedError('Operator stop')

class Link:
    def __init__(self,port,preview=None):
        self.preview=preview
        self.supervised=False
        self.lastbeat=0.
        self.target=''
        self.auto=None      # callable: source is empty while the arm holds the part
        self.moving=False
        self.dev=serial.Serial(port,115200,timeout=.04,write_timeout=.25)
        self.dev.reset_input_buffer()

    def pulse(self):
        now=time.monotonic()
        if self.supervised and now-self.lastbeat>.15:
            self.dev.write(b'HB\n')
            self.lastbeat=now

    def ask(self,cmd,expect,timeout=4):
        require(len(cmd)<126,'Long command')
        self.dev.write((cmd+'\n').encode('ascii'))
        limit=time.monotonic()+timeout
        buf=b''
        while time.monotonic()<limit:
            if self.supervised:
                self.preview('Moving / checking - ESC stops')
                self.pulse()
            check_stop()
            buf+=self.dev.readline()
            if not buf.endswith(b'\n'):
                continue
            line=buf.decode('ascii','replace').strip()
            buf=b''
            if 'ERR ' in line or line.startswith('STOP'):
                raise RuntimeError(line)
            if self.supervised and not line.startswith(expect):
                raise RuntimeError('Unexpected reply: '+line)
            if line.startswith(expect):
                return line
        raise TimeoutError(cmd)

    def boxes(self,boxes):
        require(len(boxes)<=16,'More than 16 keep-out boxes')
        self.ask('CLR','CLEARED')
        for b in boxes:
            self.ask('BOX '+args_line(b),'BOXED')

    def cost(self,task,boxes):
        self.boxes(boxes)
        resp=self.ask('EST '+task,('COST ','REJECT '))
        if resp.startswith('REJECT'):
            print(resp,task)
            return math.inf
        return float(resp.split()[1])

    def confirm(self,step):
        labels=['Home reached. HOLD THE PART, then 0 moves jaws to Home gap','MoveJ above correct part','MoveL down, jaws aligned',
                'J5 holding part - confirm BEFORE lift','MoveL lifted, part still held',
                'Transfer above correct free pallet, part held','MoveL at correct pallet, ready to release',
                'J5 open, part on pallet','MoveL clear of pallet','Home reached, placement verified']
        if self.auto is not None and step!=0:
            return self.confirm_auto(step,labels[step])
        start=time.monotonic()
        while time.monotonic()-start<20:
            self.preview(f'{step}: {labels[step]}')
            self.pulse()
            if self.dev.in_waiting:
                raise RuntimeError('Controller interrupted confirmation')
            key=cv.waitKey(15)&255
            if key in (27,ord('q'),ord('n')):
                raise InterruptedError('Confirmation declined')
            if key==ord(str(step)) and time.monotonic()-start>=.5:
                return
            if key!=255:
                raise RuntimeError('Wrong or premature confirmation')
        raise TimeoutError('Confirmation missing')

    def confirm_auto(self,step,label):
        # Servos give no feedback. Let them settle, then use the camera where
        # the arm has cleared the source: part gone from there before release.
        hold=1. if step in (3,7) else .4
        start=time.monotonic()
        while time.monotonic()-start<hold:
            self.preview(f'AUTO {step}: {label}')
            self.pulse()
            check_stop()
            if self.dev.in_waiting:
                raise RuntimeError('Controller interrupted confirmation')
        if step==5:
            require(self.auto(),'Part not picked up: still at source')

    def supervise(self,cmd,steps,timeout,verify_end=None):
        self.supervised=True
        self.moving=True
        self.lastbeat=0.
        try:
            for step in steps:
                reply=self.ask(cmd,'WAIT ',timeout).split()
                require(len(reply)==3 and reply[:2]==['WAIT',str(step)]
                        and reply[2].isdigit() and 0<int(reply[2])<=999999,'Invalid step or ticket')
                if step==9:
                    require(verify_end is not None and verify_end(),'Placement uncertain')
                self.confirm(step)
                cmd=f'ACK {step} {reply[2]}'
            expected='RESET DONE' if step==0 else 'DONE'
            require(self.ask(cmd,expected)==expected,'Missing final confirmation')
        except BaseException:
            self.dev.write(b'FLT\n')
            raise
        finally:
            self.supervised=False

    def move(self,task,boxes,cost,verify_end):
        self.ask('RDY','READY STEP9')
        self.boxes(boxes)
        self.supervise('JOB '+task,range(1,10),cost*1.5+5,verify_end)

    def recover(self):
        self.dev.reset_input_buffer()
        self.supervise('RST CLEAR',[0],60)
        self.ask('RDY','READY STEP9')

def choose(scene,cfg,link,only=None,skip=()):
    best=None
    for p in scene:
        color,x,y=p
        if not is_source(cfg,x,y) or any(dist(p,s)<5 for s in skip):
            continue
        if only and (color!=only[0] or dist(only,p)>3):
            continue
        boxes=cfg['boxes'].copy()
        r=cfg['object_radius']
        for q in scene:
            if q is not p:
                _,a,b=q
                boxes.append([a-r,b-r,0,a+r,b+r,cfg['object_top']])
        for xyz in cfg['bins'].get(color,[]):
            dst=(color,*xyz[:2])
            if any(dist(q,dst)<cfg['clearance'] for q in scene):
                continue
            tilt=abs(tool_pitch(*xyz)-tool_pitch(x,y,cfg['pick_z']))
            if tilt>cfg.get('max_tilt_deg',180):   # a tall part would land on its edge
                print(f'SKIP place {xyz[:2]}: part would land tilted {tilt:.0f} deg',flush=True)
                continue
            ox,oy=cfg.get('robot_offset',[0,0])
            task=args_line([x+ox,y+oy,cfg['pick_z'],0,xyz[0]+ox,xyz[1]+oy,xyz[2],0,cfg['grip'][color]])
            cost=link.cost(task,boxes)
            if math.isfinite(cost) and (best is None or cost<best[0]):
                best=(cost,task,boxes,p,dst)
    return best

def cycle(snapshot,cfg,link,source_empty=None):
    scene=snapshot()
    skip=list(getattr(snapshot,'rotate',()))
    choice=choose(scene,cfg,link,skip=skip)
    if not choice:
        left=[p for p in scene if is_source(cfg,*p[1:3])]
        if left and len(skip)>=len(left):
            raise RuntimeError('Turn the part: see ROTATE label')
        if left:
            raise RuntimeError('No free place point, too much tilt or no safe path')
        return False
    cost,task,boxes,src,dst=choice
    require(match_scene(scene,snapshot(),cfg.get('max_cross_error_mm') or 3) is not None,'Scene changed during planning')
    link.target=f'{src[0]}  pick XY {src[1]:.1f}, {src[2]:.1f}  ->  pallet XY {dst[1]:.1f}, {dst[2]:.1f} mm'
    print('JOB',task,flush=True)
    def verify_end():
        status=verify(scene,snapshot(),src,dst)
        print('Verification:',status,flush=True)
        return status=='success'
    link.auto=(lambda:source_empty(src)) if source_empty else None
    try:
        link.move(task,boxes,cost,verify_end)
    finally:
        link.auto=None
    return True

def hover(snapshot,cfg,link):
    """Point at the first part from 50 mm above, then return Home on a key."""
    parts=[p for p in snapshot() if is_source(cfg,*p[1:3])]
    require(parts,'No part in reach')
    color,x,y=parts[0]
    ox,oy=cfg.get('robot_offset',[0,0])
    link.boxes(cfg['boxes'])
    link.target=f'{color} camera XY {x:.1f}, {y:.1f}   offset {ox:g}, {oy:g}'
    print('HOVER',link.target,flush=True)
    try:
        link.ask('X '+args_line([x+ox,y+oy,cfg['pick_z']+50,0,G_OPEN_DEG,4]),'DONE',30)
    except BaseException:
        link.dev.write(b'S\n')
        raise
    while True:
        link.preview('HOVER: compare jaw centre with the part. SPACE = back Home')
        key=cv.waitKey(30)&255
        if key==32:
            break
        if key in (27,ord('q')):
            raise InterruptedError('Stopped above the part')
    link.ask('H 4','DONE',30)
    link.target=''

def validate(cfg,cal,need_bins=True):
    ox,oy=cfg.get('robot_offset',[0,0])
    require(abs(ox)<=15 and abs(oy)<=15,'robot_offset above 15 mm: recheck Home first')
    require(cfg['retries']==0,'STEP9 requires retries=0')
    require(0<cfg['object_radius']<50 and 0<cfg['object_top']<300 and
            0<cfg['min_area'] and cfg['clearance']>=35,'Invalid object settings')
    require(0<cfg['pick_z']<300 and len(cfg['boxes'])<=16,'Invalid station')
    for b in cfg['boxes']:
        require(len(b)==6 and all(b[i]<b[i+3] for i in range(3)),'Bad box')
    x,y,X,Y=cfg['pick_rect']
    require(x<X and y<Y,'Bad pick area')
    def inside(u,v):
        require(cv.pointPolygonTest(cal['hull'],(float(u),float(v)),True)>=5,'Outside calibrated region')
    slots=[]
    for color,points in cfg['bins'].items():
        require(color in HSV and 0<cfg['grip'][color]<=56,'Invalid color or closing angle')
        for u,v,z in points:
            inside(u,v)
            zone=cfg.get('robot_zone') or [0,0,0,0]
            require(0<z<300 and reachable(cfg,u,v),f'{color}: place point out of reach')
            require(not (zone[0]<=u<=zone[2] and zone[1]<=v<=zone[3]),f'{color}: place point under the arm')
            require(all(math.dist((u,v),s)>=cfg['clearance'] for s in slots),f"{color}: place points closer than {cfg['clearance']} mm")
            slots.append((u,v))
    require(slots or not need_bins,'No place points. Run --teach first')

def teach(read,cal,cfg,path):
    """Click place points in the picture. A click on a cube takes its centre and
    colour, a click on the bare stand uses the selected colour."""
    bins={k:[list(b) for b in v] for k,v in cfg['bins'].items()}
    for k in HSV:
        bins.setdefault(k,[])
    state=dict(color='RED',note='Click a cube or the stand',parts=[])
    Hi=np.linalg.inv(cal['H'])
    def click(event,u,v,flags,data):
        if event!=cv.EVENT_LBUTTONDOWN:
            return
        uv=undistort([[u,v]],cal['K'],cal['D'])
        x,y=project(uv,cal['H'])[0]
        hit=[p for p in state['parts'] if dist(p,('',x,y))<14]
        if hit:
            color,x,y=hit[0]
        else:
            color=state['color']
            if 'Hs' not in cal:
                state['note']='Put a cube there and click it'
                return
            x,y=project(uv,cal['Hs'])[0]
        trial={k:[list(b) for b in s] for k,s in bins.items()}
        trial[color].append([round(float(x),1),round(float(y),1),cfg['pick_z']])
        try:
            validate(dict(cfg,bins=trial),cal)
        except ValueError as exc:
            state['note']='REFUSED '+str(exc)
            return
        bins[color]=trial[color]
        state['color']=color
        state['note']=f'{color} place {len(bins[color])}: {x:.1f}, {y:.1f}'
        print(state['note'],flush=True)
    cv.namedWindow('Teach')
    cv.setMouseCallback('Teach',click)
    while True:
        frame=read()
        d=[]
        detect(frame,cal,cfg['min_area'],details=d)
        state['parts']=[(i['color'],i['x'],i['y']) for i in d if i['status']!='OUTSIDE']
        for color,slots in bins.items():
            for n,(x,y,_) in enumerate(slots):
                p=project([[x,y]],Hi)
                p=cv.projectPoints(np.array([[*(np.linalg.inv(cal['K'])@[*p[0],1])]]),np.zeros(3),np.zeros(3),cal['K'],cal['D'])[0].ravel()
                q=(round(p[0]),round(p[1]))
                cv.drawMarker(frame,q,INK[color],cv.MARKER_SQUARE,46,2)
                cv.putText(frame,f'{color}{n+1}',(q[0]-20,q[1]-30),cv.FONT_HERSHEY_SIMPLEX,.6,INK[color],2)
        cv.putText(frame,'1 RED  2 GREEN  3 BLUE  4 YELLOW | U undo | C clear colour | ENTER save | ESC quit',(20,30),cv.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
        cv.putText(frame,state['color']+' | '+state['note'],(20,58),cv.FONT_HERSHEY_SIMPLEX,.6,INK[state['color']],2)
        cv.imshow('Teach',frame)
        k=cv.waitKey(20)&255
        if k in (27,ord('q')):
            return False
        if ord('1')<=k<=ord('4'):
            state['color']=('RED','GREEN','BLUE','YELLOW')[k-ord('1')]
        if k==ord('u') and bins[state['color']]:
            bins[state['color']].pop()
        if k==ord('c'):
            bins[state['color']].clear()
        if k in (10,13):
            cfg['bins']={c:s for c,s in bins.items() if s}
            try:
                validate(cfg,cal)
            except ValueError as exc:
                state['note']=str(exc)
                continue
            text=json.dumps(cfg,indent=2)+'\n'
            tmp=path.with_suffix('.tmp')
            tmp.write_text(text,encoding='utf-8')
            tmp.replace(path)
            print('Saved place points to',path,flush=True)
            return True

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--camera',type=int,default=0)
    parser.add_argument('--calibrate',type=Path,help='Folder of chessboard images')
    parser.add_argument('--points',type=Path,default=ROOT/'points.csv')
    parser.add_argument('--grid',nargs=2,type=int,default=(9,6))
    parser.add_argument('--square',type=float,default=20)
    parser.add_argument('--mark',type=Path,help='CSV of x_mm,y_mm,holdout in click order')
    parser.add_argument('--port',help='Explicitly enable serial control, e.g. COM5')
    parser.add_argument('--station',type=Path,default=ROOT/'station.json')
    parser.add_argument('--cal',type=Path,default=ROOT/'camera.npz')
    parser.add_argument('--scan',action='store_true',help='List working camera indices 0..5 and exit')
    parser.add_argument('--masks',action='store_true',help='Display colour masks')
    parser.add_argument('--board',type=Path,help='Folder of chessboard images: lens + robot frame from the sheet on the stand')
    parser.add_argument('--teach',action='store_true',help='Click and save the place points of each colour')
    parser.add_argument('--hover',action='store_true',help='T points at a part without picking it')
    parser.add_argument('--auto',action='store_true',help='SPACE runs part after part without digit keys')
    parser.add_argument('--log',action='store_true',help='Log detections once per second')
    opt=parser.parse_args()
    if opt.scan:
        scan_cameras()
        return
    if opt.mark:
        frame=cv.imread(str(ROOT/'plane.png'))
        require(frame is not None and frame.shape[:2][::-1]==SIZE,'Press P in preview first')
        with opt.mark.open(encoding='utf-8-sig') as f:
            marks=list(csv.reader(f))[1:]
        require(len(marks)>=12,'At least 12 marks')
        clicks=[]
        def click(event,x,y,flags,data):
            if event==cv.EVENT_LBUTTONDOWN and len(clicks)<len(marks):
                clicks.append((x,y))
        cv.namedWindow('Points')
        cv.setMouseCallback('Points',click)
        while True:
            view=frame.copy()
            for i,pt in enumerate(clicks):
                cv.circle(view,pt,4,(0,255,255),-1)
            text='ENTER save' if len(clicks)==len(marks) else 'Next XY: '+str(marks[len(clicks)][:2])
            cv.putText(view,text+'  U undo',(10,32),cv.FONT_HERSHEY_SIMPLEX,.8,(0,255,0),2)
            cv.imshow('Points',view)
            k=cv.waitKey(20)&255
            if k==27: return
            if k==ord('u') and clicks: clicks.pop()
            if k in (10,13) and len(clicks)==len(marks): break
        with opt.points.open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['u','v','x_mm','y_mm','holdout'])
            for uv,mark in zip(clicks,marks):writer.writerow([*uv,*mark])
        return
    if opt.board:
        cfg=json.loads(opt.station.read_text(encoding='utf-8-sig'))
        grid=tuple(opt.grid)
        K,D=intrinsics(opt.board,grid,opt.square)
        choices=board_points(cfg['board'],grid,opt.square)
        cap=cv.VideoCapture(opt.camera)
        cap.set(cv.CAP_PROP_FRAME_WIDTH,SIZE[0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT,SIZE[1])
        pick,history=0,[]
        try:
            while True:
                ok,frame=cap.read()
                require(ok and frame.shape[:2][::-1]==SIZE,'Camera unavailable or wrong resolution')
                c=locate_board(frame,grid)
                text='Board not fully visible. Move the arm aside'
                fit_now=None
                if c is None:
                    history.clear()
                else:
                    if history and np.abs(history[-1]-c).max()>20:
                        history.clear()
                    history=(history+[c])[-10:]
                    rv,tv,rms=board_pose(np.mean(history,axis=0),choices[pick],K,D)
                    spread=float(np.abs(np.array(history)-np.mean(history,axis=0)).max())
                    good=len(history)==10 and rms<=1 and spread<=1
                    text=f'RMS {rms:.2f} px  '+('ENTER saves | R turns 180' if good else 'hold still')
                    if good:
                        fit_now=(rv,tv,rms)
                    z=cfg['board']['z']
                    marks=[('X+',(cfg['board']['center'][0]+90,cfg['board']['center'][1]),(0,255,255))]
                    marks.append(('ROBOT',(60,0),(255,255,255)))
                    marks.append(('LEFT Y+',(cfg['board']['center'][0],130),(0,255,255)))
                    pts=np.array([[*m[1],z] for m in marks],np.float64)
                    uv=cv.projectPoints(pts,rv,tv,K,D)[0].reshape(-1,2)
                    for (name,_,ink),p in zip(marks,uv):
                        if np.isfinite(p).all() and np.abs(p).max()<5000:
                            q=(round(p[0]),round(p[1]))
                            cv.drawMarker(frame,q,ink,cv.MARKER_CROSS,26,2)
                            cv.putText(frame,name,(q[0]+8,q[1]-8),cv.FONT_HERSHEY_SIMPLEX,.6,ink,2)
                cv.putText(frame,text,(20,35),cv.FONT_HERSHEY_SIMPLEX,.7,(20,215,255),2)
                cv.putText(frame,'ROBOT must point at the robot base. If not, press R',(20,65),cv.FONT_HERSHEY_SIMPLEX,.55,(20,215,255),2)
                cv.imshow('Board',frame)
                k=cv.waitKey(20)&255
                if k in (27,ord('q')):
                    return
                if k==ord('r'):
                    pick=1-pick
                    history.clear()
                if k in (10,13) and fit_now:
                    rv,tv,rms=fit_now
                    H=plane_homography(rv,tv,K,cfg['object_top'])
                    hull=visible_hull(H,K,D,cfg['work_area'])
                    Hs=plane_homography(rv,tv,K,cfg['board']['z'])
                    np.savez(opt.cal,K=K,D=D,H=H,Hs=Hs,hull=hull,camera=opt.camera,
                             C=(-cv.Rodrigues(rv)[0].T@tv).ravel(),top=[cfg['object_top'],cfg['object_top']-cfg['board']['z']])
                    print('Saved',opt.cal,'board RMS px',round(rms,3))
                    return
        finally:
            cap.release()
            cv.destroyAllWindows()
    if opt.calibrate:
        require(opt.square>0 and min(opt.grid)>=3,'Check grid and square sizes')
        K,D=intrinsics(opt.calibrate,tuple(opt.grid),opt.square)
        with opt.points.open(encoding='utf-8-sig') as f:
            rows=list(csv.reader(f))[1:]
        H,hull=fit(rows,K,D)
        np.savez(opt.cal,K=K,D=D,H=H,hull=hull,camera=opt.camera)
        print('Saved',opt.cal)
        return
    cal=None
    if opt.cal.exists():
        with np.load(opt.cal,allow_pickle=False) as data:
            cal={key:data[key] for key in ('K','D','H','Hs','hull','camera','C','top') if key in data}
    cfg=json.loads(opt.station.read_text(encoding='utf-8-sig'))
    if cal is not None:
        require(int(cal['camera'])==opt.camera,'Camera index mismatch')
    if opt.port:
        require(cfg.get('cube20') is True and cfg['object_radius']>=math.sqrt(200),
                'Use the 20 mm cube profile')
        require(all(0<float(v)<=GRIP_LIMIT_DEG for v in cfg['grip'].values()),'J5 exceeds cube limit')
        require(cfg.get('jaw_offset_deg') is not None and math.isfinite(cfg['jaw_offset_deg'])
                and cfg.get('max_cross_error_mm') is not None and 0<cfg['max_cross_error_mm']<2.,
                'Measure jaw offset and worst lateral error (<2 mm) first')
        require(cal is not None,'Missing calibration for this camera')
        validate(cfg,cal,need_bins=not opt.hover)
        require(opt.hover or cfg['commissioned'] is True,'Run --hover first, then set commissioned=true in station.json')
        require(not (opt.hover and opt.auto),'Use --hover or --auto, not both')
    cap=cv.VideoCapture(opt.camera)
    link=None
    try:
        cap.set(cv.CAP_PROP_FRAME_WIDTH,SIZE[0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT,SIZE[1])
        def read():
            ok,frame=cap.read()
            require(ok,'Camera unavailable')
            return frame
        if opt.teach:
            require(cal is not None,'Run --board first')
            teach(read,cal,cfg,opt.station)
            return
        def snapshot():
            start=time.monotonic()
            frames=[]
            while time.monotonic()-start<7:
                check_stop()
                frame=read()
                if link: link.pulse()
                # Keep draining buffered frames while the camera settles.
                if time.monotonic()-start<1:
                    continue
                d=[]
                items=detect(frame,cal,cfg['min_area'],cfg=cfg,strict=True,details=d)
                snapshot.rotate=[(i['color'],i['x'],i['y']) for i in d if i['status'].startswith('ROTATE')]
                if items is None:
                    frames.clear()
                    cv.imshow('Robot5',frame)
                    continue
                frames.append(items)
                cv.imshow('Robot5',frame)
                frames=frames[-7:]
                result=stable(frames,cfg["max_cross_error_mm"])
                if result is not None:
                    return result
            why=sorted({i['color']+' '+i['status'] for i in d if i['status'] not in ('','OUTSIDE')})
            raise RuntimeError('No stable scene: '+(', '.join(why) or 'parts moving or camera noise'))
        def source_empty(src):
            # Arm hides part of the scene now, so look only around the source.
            clear=0
            start=time.monotonic()
            while time.monotonic()-start<4:
                check_stop()
                link.pulse()
                frame=read()
                seen=detect(frame,cal,cfg['min_area'],cfg=cfg) or []
                cv.imshow('Robot5',frame)
                clear=0 if any(dist(p,src)<15 for p in seen) else clear+1
                if time.monotonic()-start>.5 and clear>=7:
                    return True
            return False
        mode='PREVIEW ONLY'
        if opt.port:
            def monitor(label):
                image=read()
                require(image.shape[:2][::-1]==SIZE,'Camera resolution changed')
                cv.putText(image,label,(20,35),cv.FONT_HERSHEY_SIMPLEX,.65,(20,215,255),2)
                cv.putText(image,'Verify physically. Press matching digit after 0.5s | N / ESC = STOP',
                           (20,70),cv.FONT_HERSHEY_SIMPLEX,.55,(20,215,255),2)
                if link.target:
                    cv.putText(image,link.target,(20,105),cv.FONT_HERSHEY_SIMPLEX,.64,(20,215,255),2)
                cv.imshow('Robot5',image)
            link=Link(opt.port,monitor)
            def recover_screen(reason):
                link.target=''
                print('LOCK:',reason,flush=True)
                link.dev.write(b'FLT\n')
                armed=False
                while True:
                    monitor('H: path CLEAR, lift then Home, jaws stay closed' if armed else 'LOCKED | R: reset review | J: J5 power off (part may fall) | ESC: quit locked')
                    key=cv.waitKey(30)&255
                    if key in (27,ord('q')):
                        raise InterruptedError('Stopped - lock retained')
                    if key==ord('r'):
                        armed=True
                    elif key==ord('j'):
                        try:
                            link.dev.reset_input_buffer()
                            link.ask('D 5','LOCK J5 OFF')
                        except Exception as exc:
                            print('J5 off failed:',exc,flush=True)
                    elif armed and key==ord('h'):
                        try:
                            link.recover()
                            return
                        except Exception as exc:
                            print('RESET failed:',exc,flush=True)
                            armed=False
            try:
                link.ask('RDY','READY STEP9')
            except RuntimeError as exc:
                if 'STOP LOCK' not in str(exc):
                    raise
                recover_screen(exc)
            mode=('T: point at part, no pick | ESC: exit' if opt.hover else
                  'AUTO - SPACE: start | ESC: exit' if opt.auto else
                  'SPACE: confirm Home & start one cycle | ESC: exit')
        last_log=-math.inf
        running=False
        while True:
            im=read()
            records=[] if opt.log and time.monotonic()-last_log>=1 else None
            detect(im,cal,cfg['min_area'],cfg=cfg,masks=opt.masks,details=records)
            if records is not None:
                print(json.dumps(records,allow_nan=False),flush=True)
                last_log=time.monotonic()
            cv.putText(im,mode,(20,35),cv.FONT_HERSHEY_SIMPLEX,.75,(255,255,255),2)
            cv.imshow('Robot5',im)
            key=cv.waitKey(15)&255
            if key in (27,ord('q')):
                break
            if key==ord('c'):
                folder=ROOT/'boards'
                folder.mkdir(exist_ok=True)
                cv.imwrite(str(folder/f'{time.time_ns()}.png'),read())
            if key==ord('p'):
                cv.imwrite(str(ROOT/'plane.png'),read())
            if link and opt.hover:
                if key==ord('t'):
                    hover(snapshot,cfg,link)
                continue
            if link and (key==32 or running):
                running=opt.auto
                link.moving=False
                try:
                    if not cycle(snapshot,cfg,link,source_empty if opt.auto else None):
                        running=False
                        mode='No part in pick area. SPACE: start | ESC: exit'
                        print(mode,flush=True)
                except InterruptedError:
                    if not link.moving:
                        raise
                    running=False
                    recover_screen('Stopped by operator')
                except Exception as exc:
                    running=False
                    if link.moving:
                        recover_screen(exc)
                        mode='Recovered. SPACE: start | ESC: exit'
                    else:       # nothing has moved yet, no need to lock
                        link.dev.reset_input_buffer()
                        mode='NOT STARTED: '+str(exc)[:60]
                        print(mode,flush=True)
    finally:
        if link:
            link.dev.close()
        cap.release()
        cv.destroyAllWindows()

if __name__=='__main__':
    main()
