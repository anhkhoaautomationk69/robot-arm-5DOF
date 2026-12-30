function export_robot5_matrices
% The text console uses one line per label. The viewer stacks the indices.
raw = evalc('printMatrices');
plain = raw;
html = '';
blocks = regexp(raw,'\n\s*\n','split');
for k=1:numel(blocks)
    block = strtrim(blocks{k});
    if isempty(block), continue, end
    lines = splitlines(string(block));
    label = char(lines(1));
    parts = regexp(label,'^([A-Z])\^([^_]+)_(\w+) =$','tokens','once');
    if ~isempty(parts)
        top = parts{2}; bottom = parts{3};
        if strcmp(top,'i-1')
            up = char([8305 8315 185]);
            down = char(7522);
        else
            digits = [8304 185 178 179];
            up = char(digits(str2double(top)+1));
            if strcmp(bottom,'TCP')
                down = '_TCP';
            else
                down = char(8320+str2double(bottom));
            end
        end
        plain = strrep(plain,label,[parts{1} up down ' =']);
        title = sprintf('<i>%s</i><span class="idx"><span>%s</span><span>%s</span></span> =',parts{:});
    elseif strcmp(label,'Euler ZYX (deg) =')
        title = label;
    else
        html = [html '<div class="note">' block '</div>']; %#ok<AGROW>
        continue
    end
    body = char(join(lines(2:end),newline));
    html = [html '<section><div class="title">' title '</div><pre>' body '</pre></section>']; %#ok<AGROW>
end
fprintf('%s',plain)
folder = fileparts(mfilename('fullpath'));
css = ['body{font:16px Arial;color:#102f42;background:#f3f7fa;margin:20px auto;max-width:980px;padding:0 14px}' ...
    'section,.note{background:white;margin:12px 0;padding:16px 22px;border-radius:8px;break-inside:avoid}' ...
    '.note{white-space:pre-wrap;line-height:1.55;background:#e1f1f2}' ...
    '.title{font:26px Georgia,serif;color:#005960;display:flex;align-items:center}' ...
    '.idx{display:inline-grid;font:15px/14px Georgia,serif;margin:0 9px 0 2px;white-space:nowrap}' ...
    'pre{font:16px/1.45 Consolas,monospace;margin:10px 0 0;overflow-x:auto}' ...
    '@media print{body{padding:0;margin:0}pre{font-size:11px}.note{font-size:12px}}'];
page = ['<!doctype html><html lang="vi"><meta charset="utf-8"><title>Robot 5 | DH</title>' ...
    '<style>' css '</style><body>' html '</body></html>'];
writeUTF8(fullfile(folder,'Home.txt'),plain)
writeUTF8(fullfile(folder,'Home.html'),page)
if usejava('desktop')
    f = findall(groot,'Type','figure','Tag','Robot5DHViewer');
    if isempty(f)
        f = uifigure('Name','Robot 5 | DH','Tag','Robot5DHViewer','Position',[80 80 980 660]);
        grid = uigridlayout(f,[1 1],'Padding',[0 0 0 0]);
        f.UserData = uihtml(grid,'HTMLSource',page);
    else
        f = f(1);
        viewer = f.UserData;
        viewer.HTMLSource = page;
        figure(f)
    end
end
end

function writeUTF8(file,content)
fid = fopen(file,'w','n','UTF-8');
assert(fid>=0,'Cannot write %s',file)
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'%s',content);
end

function printMatrices
% Standard DH, mm and degrees. Jacobian inputs are in rad/s.
[T,Ti,DH] = robot_arm_dh(zeros(1,4),0);
J = robot_arm_jacobian(zeros(1,4),0);
R = T(1:3,1:3);
yaw   = atan2d(R(2,1),R(1,1));
pitch = atan2d(-R(3,1),hypot(R(1,1),R(2,1)));
roll  = atan2d(R(3,2),R(3,3));

disp('MA TRAN TONG QUAT   |   DH chuan, mm, deg')
disp('Chi so tren ben phai = he quy chieu, chi so duoi = he duoc bieu dien.')
disp('ti = theta_i, ci = cosd(ti), si = sind(ti)')
disp('Ca = cosd(alpha_i), Sa = sind(alpha_i)')
Ai = ["ci" "-si*Ca"  "si*Sa" "ai*ci"
      "si"  "ci*Ca" "-ci*Sa" "ai*si"
      "0"   "Sa"     "Ca"    "di"
      "0"   "0"      "0"     "1"];
showFormula("A^i-1_i",Ai)
disp('t1 = q1,  t2 = -114.106992392-q2,  t3 = -158.417158264-q3,  t4 = 92.026467921+q4')
disp('c23 = cosd(t2+t3), s23 = sind(t2+t3)')
fprintf('a1 = %.9f, a2 = %.9f, a3 = %.9f\n',DH(1:3,3))
fprintf('d1 = %.9f, d3 = %.9f, d4 = %.9f\n',DH([1 3 4],2))
disp('r2 = a1+a2*c2,  r3 = r2+a3*c23,  z3 = d1-a2*s2-a3*s23')
disp('r4 = r3+d4*s23,  z4 = z3+d4*c23')

A1 = ["c1" "0" "-s1" "a1*c1"
      "s1" "0"  "c1" "a1*s1"
      "0" "-1"  "0"  "d1"
      "0"  "0"  "0"  "1"];
A2 = ["c2" "-s2" "0" "a2*c2"
      "s2"  "c2" "0" "a2*s2"
      "0"   "0"  "1" "0"
      "0"   "0"  "0" "1"];
A3 = ["c3" "0"  "s3" "a3*c3"
      "s3" "0" "-c3" "a3*s3"
      "0"  "1"  "0"  "d3"
      "0"  "0"  "0"  "1"];
A4 = ["c4" "-s4" "0" "0"
      "s4"  "c4" "0" "0"
      "0"   "0"  "1" "d4"
      "0"   "0"  "0" "1"];
T02 = ["c1*c2" "-c1*s2" "-s1" "r2*c1"
       "s1*c2" "-s1*s2"  "c1" "r2*s1"
       "-s2"   "-c2"     "0"  "d1-a2*s2"
       "0"     "0"       "0"  "1"];
T03 = ["c1*c23" "-s1" "c1*s23" "r3*c1-d3*s1"
       "s1*c23"  "c1" "s1*s23" "r3*s1+d3*c1"
       "-s23"    "0"  "c23"    "z3"
       "0"       "0"  "0"      "1"];
R04 = ["c1*c23*c4-s1*s4" "-c1*c23*s4-s1*c4" "c1*s23"
       "s1*c23*c4+c1*s4" "-s1*c23*s4+c1*c4" "s1*s23"
       "-s23*c4"         "s23*s4"           "c23"];
last = ["0" "0" "0" "1"];
T04 = [R04, ["r4*c1-d3*s1";"r4*s1+d3*c1";"z4"]; last];
names = ["A^0_1","A^1_2","A^2_3","A^3_4","T^0_1","T^0_2","T^0_3","T^0_4","R^0_4"];
forms = {A1,A2,A3,A4,A1,T02,T03,T04,R04};
for i=1:numel(forms)
    showFormula(names(i),forms{i})
end

% Tool offset rotated into the radial and tangential directions.
disp('TCP: dx = -0.0000495, dy = 0.00000549 (mm, he 4)')
disp('u = dx*c4-dy*s4, v = dx*s4+dy*c4')
disp('r = r4+u*c23, b = d3+v, h = z4-d1-u*s23')
disp('re = r-r2, he = h+a2*s2')
TCP = [R04, ["r*c1-b*s1";"r*s1+b*c1";"d1+h"]; last];
% Joint signs from the CAD Home convention: +, -, -, +.
Jac = ["-r*s1-b*c1" "-h*c1" "-he*c1" "-v*c1*c23-u*s1"
       "r*c1-b*s1"  "-h*s1" "-he*s1" "-v*s1*c23+u*c1"
       "0"          "r-a1"  "re"     "v*s23"
       "0"          "s1"    "s1"     "c1*s23"
       "0"          "-c1"   "-c1"    "s1*s23"
       "1"          "0"     "0"      "c23"];
showFormula("T^0_TCP",TCP)
showFormula("J^0_TCP",Jac)
disp('rij = phan tu hang i, cot j cua ma tran quay tu he 4 ve he 0, thu tu yaw, pitch, roll. Dieu kien: hypot(r11,r21) > 0.')
showFormula("Euler ZYX (deg)",["atan2d(r21,r11)" "atan2d(-r31,hypot(r11,r21))" "atan2d(r32,r33)"])

fprintf('\n\nHOME    q1 = q2 = q3 = q4 = g = 0 deg\n')
B = eye(4);
for i=1:4
    showMatrix(names(i),B\Ti{i})
    B = Ti{i};
end
for i=1:4
    showMatrix(names(i+4),Ti{i})
end
showMatrix("R^0_4",R)
showMatrix("T^0_TCP",T)
showMatrix("J^0_TCP",J)
showMatrix("Euler ZYX (deg)",[yaw pitch roll])
end

function showFormula(name,M)
showName(name)
width = max(strlength(M),[],1)+3;
for i=1:size(M,1)
    for j=1:size(M,2)
        fprintf('%-*s',width(j),char(M(i,j)))
    end
    fprintf('\n')
end
fprintf('\n')
end

function showMatrix(name,M)
showName(name)
M(abs(M) < 0.5e-8) = 0;
fprintf([repmat('%15.8f',1,size(M,2)) '\n'],M.')
end

function showName(name)
fprintf('\n%s =\n',name)
end
