from sorter import *
import tempfile
temp=tempfile.TemporaryDirectory()
out=Path(temp.name)
out.mkdir(exist_ok=True)
board=np.zeros((700,1000),np.uint8)
for y in range(7):
    for x in range(10):
        board[y*100:y*100+100,x*100:x*100+100]=(x+y)%2*255
K=np.array([[900.,0,640],[0,900.,360],[0,0,1]])
world=np.float32([[-100,-70,0],[100,-70,0],[100,70,0],[-100,70,0]])
for i in range(12):
    dst=cv.projectPoints(world,np.array([.23*np.sin(i),.36*np.cos(i),.1*np.sin(i*3)]),np.array([60.*np.cos(i*2),40.*np.sin(i*2),390.+25*i]),K,None)[0]
    M=cv.getPerspectiveTransform(np.float32([[0,0],[1000,0],[1000,700],[0,700]]),dst)
    cv.imwrite(str(out/f'{i}.png'),cv.warpPerspective(board,M,SIZE,borderValue=130))
kk,d=intrinsics(out,(9,6),20)
print('Estimated fx fy',kk[0,0],kk[1,1])
assert abs(kk[0,0]-900)<25

