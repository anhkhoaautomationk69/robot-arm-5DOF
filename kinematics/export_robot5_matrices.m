function export_robot5_matrices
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

fprintf('\nHOME    q1 = q2 = q3 = q4 = g = 0 deg\n')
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
% Stack both indices to the right, even in a plain-text Command Window.
parts = regexp(char(name),'^([A-Z])\^([^_]+)_(.+)$','tokens','once');
if isempty(parts)
    fprintf('\n%s =\n',name)
else
    pad = blanks(max(length(parts{2}),length(parts{3})));
    fprintf('\n %s\n%s%s =\n %s\n',parts{2},parts{1},pad,parts{3})
end
end
