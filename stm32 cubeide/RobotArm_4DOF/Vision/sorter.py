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

# Adapted from camera_detect_color_shape_xyz.py. Colour selects the bin.
KERNEL = np.ones((3,3),np.uint8)
INK = {'RED':(65,85,255),'BLUE':(255,170,65),'GREEN':(70,240,95),'YELLOW':(30,225,255)}
GAP_OPEN_MM = 20.4   # robot_kin.h, G_OPEN = 0

def grip_gap(angle):
    # Same rack geometry as rk_gap(), with the two-decimal serial command.
    return GAP_OPEN_MM - 12.0*math.radians(float(f'{angle:.2f}'))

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
    length,width=sorted(cv.minAreaRect(c)[1],reverse=True)
    radius=float(np.linalg.norm(c[:,0,:]-[x,y],axis=1).max())
    return dict(shape=classify_shape(c),x=x,y=y,length=length,width=width,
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
            u,v,w,h=cv.boundingRect(c)
            status=''
            if cal is not None:
                margin=cv.pointPolygonTest(cal['hull'],(x,y),True)
                if margin < -item['radius']:
                    status='OUTSIDE'
                elif margin<item['radius'] or u==0 or v==0 or u+w>=SIZE[0] or v+h>=SIZE[1]:
                    status='EDGE'
                elif cfg is not None:
                    lo,bot,hi,top=cfg['pick_rect']
                    if lo<=x<=hi and bot<=y<=top and item['width']>=GAP_OPEN_MM:
                        status='TOO WIDE'
                    elif item['radius']>cfg['object_radius']:
                        status='CHECK RADIUS'
                    elif (lo<=x<=hi and bot<=y<=top and color in cfg['grip']
                          and 2*item['radius']<=grip_gap(cfg['grip'][color])):
                        # Even the maximum span cannot bridge the commanded gap.
                        status='TOO SMALL'
                if status not in ('OUTSIDE','EDGE'):
                    found.append((color,x,y))
                if status and status!='OUTSIDE':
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

def stable(frames):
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
        if np.linalg.norm(xy-mid,axis=1).max()>2.5:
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
        return 'retry'
    return 'uncertain'

def args_line(values):
    return ' '.join(f'{x:.2f}' for x in values)

def check_stop():
    if cv.waitKey(1)&255 in (27,ord('q')):
        raise InterruptedError('Operator stop')

class Link:
    def __init__(self,port,preview=None):
        self.preview=preview
        self.dev=serial.Serial(port,115200,timeout=.15,write_timeout=1)
        self.dev.reset_input_buffer()

    def ask(self,cmd,expect,timeout=4):
        require(len(cmd)<126,'Long command')
        self.dev.write((cmd+'\n').encode('ascii'))
        limit=time.monotonic()+timeout
        buf=b''
        while time.monotonic()<limit:
            if expect=='DONE' and self.preview:
                self.preview()
            check_stop()
            buf+=self.dev.readline()
            if not buf.endswith(b'\n'):
                continue
            line=buf.decode('ascii','replace').strip()
            buf=b''
            if 'ERR ' in line or line.startswith('STOP'):
                raise RuntimeError(line)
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

    def move(self,task,boxes,cost):
        self.ask('RDY','READY SORT6')
        self.boxes(boxes)
        try:
            check_stop()
            self.ask('O '+task,'DONE',cost*1.5+10)
        except BaseException:
            self.dev.write(b'S\n')
            raise

def choose(scene,cfg,link,only=None):
    lo,bot,hi,top=cfg['pick_rect']
    best=None
    for p in scene:
        color,x,y=p
        if not (lo<=x<=hi and bot<=y<=top):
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
            task=args_line([x,y,cfg['pick_z'],0,*xyz,0,cfg['grip'][color]])
            cost=link.cost(task,boxes)
            if math.isfinite(cost) and (best is None or cost<best[0]):
                best=(cost,task,boxes,p,dst)
    return best

def cycle(snapshot,cfg,link):
    original=None
    for attempt in range(1+cfg['retries']):
        scene=snapshot()
        choice=choose(scene,cfg,link,original)
        if not choice:
            if original:
                raise RuntimeError('Retry no longer valid')
            return False
        cost,task,boxes,src,dst=choice
        require(same(scene,snapshot()),'Scene changed during planning')
        print('Attempt',attempt+1,'seconds',cost,'O',task,flush=True)
        link.move(task,boxes,cost)
        state=verify(scene,snapshot(),src,dst)
        print('Verification:',state,flush=True)
        if state=='success':
            return True
        if state!='retry':
            raise RuntimeError('Uncertain result. Inspect source and bin')
        original=src
    raise RuntimeError('Retry limit reached')

def validate(cfg,cal):
    require(cfg['commissioned'] is True,'Confirm calibration and geometry in station.json')
    require(isinstance(cfg['retries'],int) and 0<=cfg['retries']<=2,'Retry count 0..2')
    require(0<cfg['object_radius']<50 and 0<cfg['object_top']<300 and
            0<cfg['min_area'] and cfg['clearance']>=35,'Invalid object settings')
    require(0<cfg['pick_z']<300 and len(cfg['boxes'])<=16,'Invalid station')
    for b in cfg['boxes']:
        require(len(b)==6 and all(b[i]<b[i+3] for i in range(3)),'Bad box')
    x,y,X,Y=cfg['pick_rect']
    require(x<X and y<Y,'Bad pick area')
    def inside(u,v):
        require(cv.pointPolygonTest(cal['hull'],(float(u),float(v)),True)>=5,'Outside calibrated region')
    for u in (x,X):
        for v in (y,Y):
            inside(u,v)
    slots=[]
    for color,points in cfg['bins'].items():
        require(color in HSV and 0<cfg['grip'][color]<=56,'Invalid color or closing angle')
        for u,v,z in points:
            inside(u,v)
            require(0<z<300 and math.hypot(max(0,x-u,u-X),max(0,y-v,v-Y))>=cfg['clearance'],
                    'Bin too near source')
            require(all(math.dist((u,v),s)>=cfg['clearance'] for s in slots),'Overlapping bins')
            slots.append((u,v))
    require(slots,'No bins')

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
            cal={key:data[key] for key in ('K','D','H','hull','camera')}
    cfg=json.loads(opt.station.read_text(encoding='utf-8-sig'))
    if cal is not None:
        require(int(cal['camera'])==opt.camera,'Camera index mismatch')
    if opt.port:
        require(cal is not None,'Missing calibration for this camera')
        validate(cfg,cal)
    cap=cv.VideoCapture(opt.camera)
    link=None
    try:
        cap.set(cv.CAP_PROP_FRAME_WIDTH,SIZE[0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT,SIZE[1])
        def read():
            ok,frame=cap.read()
            require(ok,'Camera unavailable')
            return frame
        def snapshot():
            start=time.monotonic()
            frames=[]
            while time.monotonic()-start<7:
                check_stop()
                frame=read()
                # Keep draining buffered frames while the camera settles.
                if time.monotonic()-start<1:
                    continue
                items=detect(frame,cal,cfg['min_area'],cfg=cfg,strict=True)
                if items is None:
                    frames.clear()
                    cv.imshow('Robot5',frame)
                    continue
                frames.append(items)
                cv.imshow('Robot5',frame)
                frames=frames[-7:]
                result=stable(frames)
                if result is not None:
                    return result
            raise RuntimeError('No stable scene. Check EDGE, TOO WIDE, TOO SMALL, CHECK RADIUS and camera visibility.')
        mode='PREVIEW ONLY'
        if opt.port:
            def monitor():
                image=read()
                cv.putText(image,'MOVING - ESC requests stop',(20,35),cv.FONT_HERSHEY_SIMPLEX,.75,(0,180,255),2)
                cv.imshow('Robot5',image)
            link=Link(opt.port,monitor)
            link.ask('RDY','READY SORT6')
            mode='SPACE: one | A: auto | ESC: stop'
        last_log=-math.inf
        autosort=False
        while True:
            im=read()
            records=[] if opt.log and time.monotonic()-last_log>=1 else None
            detect(im,cal,cfg['min_area'],cfg=cfg,masks=opt.masks,details=records)
            if records is not None:
                print(json.dumps(records,allow_nan=False),flush=True)
                last_log=time.monotonic()
            cv.putText(im,'AUTO - ESC to stop' if autosort else mode,(20,35),cv.FONT_HERSHEY_SIMPLEX,.75,(255,255,255),2)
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
            if link and (autosort or key in (32,ord('a'))):
                autosort=autosort or key==ord('a')
                if not cycle(snapshot,cfg,link):
                    print('No feasible pick or no free bin')
                    autosort=False
    finally:
        if link:
            link.dev.close()
        cap.release()
        cv.destroyAllWindows()

if __name__=='__main__':
    main()
