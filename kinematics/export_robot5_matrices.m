function export_robot5_matrices
% Rebuild the PNG plates from the current CAD Home, in the robot base.
out=fullfile(fileparts(mfilename('fullpath')),'matrices');
if ~isfolder(out), mkdir(out); end
q=zeros(1,4); g=0;
[T,Ti,DH]=robot_arm_dh(q,g);
[J,Jt]=robot_arm_jacobian(q,g);
R=T(1:3,1:3);
B=eye(4); A=cell(1,4);
for i=1:4
    A{i}=B\Ti{i};
    B=B*A{i};
    assert(norm(B-Ti{i},'fro')<1e-10)
end
tool=Ti{4}\T;
assert(norm(B*tool-T,'fro')<1e-10 && norm(R'*R-eye(3),'fro')<1e-12 && det(R)>0)
for pose=[q; 25 -40 20 15; -45 10 -20 70]'
    [U,L]=robot_arm_dh(pose',g);
    p=U(1:3,4); n=U(1:3,3); d=p-L{4}(1:3,4);
    X=L{1}(1:3,1); S=L{1}(1:3,4); E=L{2}(1:3,4);
    c=X(1); s=X(2); rS=X'*(p-S); rE=X'*(p-E); zS=p(3)-S(3); zE=p(3)-E(3);
    M=[-p(2) -c*zS -c*zE 0;p(1) -s*zS -s*zE 0;0 rS rE 0; ...
        0 s s n(1);0 -c -c n(2);1 0 0 n(3)];
    M(1:3,4)=cross(n,d);
    assert(norm(M-robot_arm_jacobian(pose',g),'fro')<1e-9)
end
cZYX=hypot(R(1,1),R(2,1)); sZYZ=hypot(R(1,3),R(2,3));
zyx=[atan2d(R(2,1),R(1,1)),atan2d(-R(3,1),cZYX),atan2d(R(3,2),R(3,3))];
zyz=[atan2d(R(2,3),R(1,3)),atan2d(sZYZ,R(3,3)),atan2d(R(3,2),-R(3,1))];
rz=@(a)[cosd(a) -sind(a) 0;sind(a) cosd(a) 0;0 0 1];
ry=@(a)[cosd(a) 0 sind(a);0 1 0;-sind(a) 0 cosd(a)];
rx=@(a)[1 0 0;0 cosd(a) -sind(a);0 sind(a) cosd(a)];
Z=rz(zyx(1));Y=ry(zyx(2));X=rx(zyx(3));
err=[norm(Z*Y*X-R,'fro'),norm(rz(zyz(1))*ry(zyz(2))*rz(zyz(3))-R,'fro')];
assert(all(err<1e-12) && cZYX>=sZYZ)
disp(zyx);disp([cZYX sZYZ]);disp(err)
save(fullfile(out,'home.mat'),'q','g','DH','A','Ti','tool','R','T','J','Jt','zyx','zyz','err')
plate(out,'rotation','Rotation   /   R 0,TCP',R,'Columns are the TCP axes x, y, z expressed in the base frame.')
plate(out,'transformation','Transformation   /   T 0,TCP',T,'T = A1 A2 A3 A4 T4,TCP     |     Translation in mm')
plate(out,'tool','Tool offset   /   T 4,TCP',tool,'From frame 4 to the centre of the jaws     |     Translation in mm')
plate(out,'jacobian','Geometric Jacobian   /   J',J,'Rows: vx, vy, vz (mm/s), wx, wy, wz (rad/s)     |     Joint rates in rad/s')
plate(out,'task_jacobian','Task Jacobian   /   Jt',Jt,'Rows: vx, vy, vz (mm/s), roll rate (rad/s)     |     Joint rates in rad/s')
G={'-py','-c zS','-c zE','ny dz - nz dy';'px','-s zS','-s zE','nz dx - nx dz';...
    '0','rS','rE','nx dy - ny dx';'0','s','s','nx';'0','-c','-c','ny';'1','0','0','nz'};
plate(out,'jacobian_general','Geometric Jacobian   /   J(q)',G,'c = cos(q1),  s = sin(q1)     |     p = TCP position,  n = roll axis,  d = TCP offset in base')
grid4(out,'link_transformations','Link transformations   /   A1 ... A4',A, ...
    {'A1   /   Base to 1','A2   /   1 to 2','A3   /   2 to 3','A4   /   3 to 4'},'Standard DH     |     Translation in mm')
grid4(out,'base_to_links','Cumulative transformations',Ti, ...
    {'T01   =   A1','T02   =   A1 A2','T03   =   A1 A2 A3','T04   =   A1 A2 A3 A4'},'Base to each link before the TCP offset     |     Translation in mm')
grid4(out,'euler_zyx','Euler ZYX   /   yaw, pitch, roll',{Z,Y,X,R}, ...
    {sprintf('Rz   /   yaw     %.7f deg',zyx(1)),sprintf('Ry   /   pitch     %.7f deg',zyx(2)),...
    sprintf('Rx   /   roll     %.7f deg',zyx(3)),'R   =   Rz Ry Rx'},'Active rotations acting on column vectors     |     Angles in degrees')
end

function plate(out,name,title,M,note)
h=168+48*size(M,1);
[f,a]=canvas(1040,h,title,note,iscell(M));
matrix(a,M,58,95,924,48*size(M,1),8,15)
finish(f,out,name)
end

function grid4(out,name,title,blocks,labels,note)
[f,a]=canvas(1240,632,title,note,false);
for i=1:4
    x=40+600*mod(i-1,2); y=100+248*floor((i-1)/2);
    label(a,x,y,labels{i},15,'left')
    matrix(a,blocks{i},x,y+25,558,174,6,12)
end
finish(f,out,name)
end

function [f,a]=canvas(w,h,title,note,general)
f=figure('Visible','off','Color','w','Units','pixels','Position',[10 10 w h],'MenuBar','none','ToolBar','none');
a=axes(f,'Position',[0 0 1 1],'XLim',[0 w],'YLim',[0 h],'YDir','reverse','Visible','off');
hold(a,'on')
label(a,40,37,title,20,'left')
tag='ROBOT 5    /    HOME';
if general, tag='ROBOT 5    /    BASE'; end
label(a,w-40,37,tag,12,'right')
line(a,[40 w-40],[68 68],'Color',[0 .52 .51],'LineWidth',2)
text(a,40,h-30,note,'FontName','Arial','FontSize',13,'Color',[.19 .35 .44],'Interpreter','none')
end

function label(a,x,y,str,sz,align)
text(a,x,y,str,'FontName','Arial','FontSize',sz,'FontWeight','bold','Color',[.04 .2 .32],...
    'HorizontalAlignment',align,'Interpreter','none')
end

function matrix(a,M,x,y,w,h,dec,sz)
for side=[0 1]
    edge=x+w*side;
    line(a,edge+(1-2*side)*[12 0 0 12],y+[0 0 h h],'Color',[0 .45 .44],'LineWidth',2)
end
[m,n]=size(M);
for i=1:m
    for j=1:n
        if iscell(M)
            v=M{i,j};
        else
            t=M(i,j); if abs(t)<0.5*10^(-dec), t=0; end
            v=sprintf('%.*f',dec,t);
        end
        text(a,x+w*(j-.5)/n,y+h*(i-.5)/m,v,'HorizontalAlignment','center',...
            'FontName','Consolas','FontSize',sz,'Interpreter','none','Color',[.05 .15 .25])
    end
end
end

function finish(f,out,name)
set(f,'PaperPositionMode','auto')
print(f,fullfile(out,[name '.png']),'-dpng','-r180')
close(f)
end
