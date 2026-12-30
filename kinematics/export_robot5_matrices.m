function export_robot5_matrices
% Standard DH. The reference point for J is the origin of frame 4.
% Home only. Columns: theta (deg), d (mm), a (mm), alpha (deg).
DH = [   0             119.650001      -0.000008314  -90
      -114.106992392     0            110.000650724    0
      -158.417158264    15.000030895   -0.813166066   90
        92.026467921   178.254832626    0              0];
A = cell(1,4);
for i = 1:4
    t = DH(i,1); d = DH(i,2); a = DH(i,3); alpha = DH(i,4);
    c = cosd(t); s = sind(t); C = cosd(alpha); S = sind(alpha);
    A{i} = [c -s*C  s*S  a*c
            s  c*C -c*S  a*s
            0    S    C    d
            0    0    0    1];
end
T04 = A{1} * A{2} * A{3} * A{4};
R04 = T04(1:3,1:3);
yaw = atan2d(R04(2,1),R04(1,1));
pitch = atan2d(-R04(3,1),hypot(R04(1,1),R04(2,1)));
roll = atan2d(R04(3,2),R04(3,3));

% d(theta_i)/d(q_i) follows the CAD joint conventions.
B = eye(4);
direction = [1 -1 -1 1];
J = zeros(6,4);
for i = 1:4
    z = direction(i)*B(1:3,3);
    J(:,i) = [cross(z,T04(1:3,4)-B(1:3,4)); z];
    B = B*A{i};
end

fprintf('\nCÔNG THỨC TỔNG QUÁT\n')
disp('  ci = cos(θi)     si = sin(θi)     C = cos(αi)   S = sin(αi)')
disp('  c23 = cos(θ2 + θ3)     s23 = sin(θ2 + θ3)')
disp('  θ1 = q1                     θ2 = -114.106992392° - q2')
disp('  θ3 = -158.417158264° - q3   θ4 =   92.026467921° + q4')
show('ⁱ⁻¹Aᵢ',["ci" "-si*C"  "si*S" "ai*ci"
             "si"  "ci*C" "-ci*S" "ai*si"
             "0"   "S"     "C"    "di"
             "0"   "0"     "0"    "1"])

fprintf('\n  r3 = a3*c23 + d4*s23       h3 = d4*c23 - a3*s23\n')
disp('  r  = a1 + a2*c2 + r3       h  = h3 - a2*s2')
show('J',["-r*s1 - d3*c1" "-h*c1"  "-h3*c1" "0"
          "r*c1 - d3*s1"  "-h*s1"  "-h3*s1" "0"
          "0"             "r - a1" "r3"     "0"
          "0"             "s1"     "s1"     "c1*s23"
          "0"             "-c1"    "-c1"    "s1*s23"
          "1"             "0"      "0"      "c23"])
show('⁰R₄',["c1*c23*c4 - s1*s4" "-c1*c23*s4 - s1*c4" "c1*s23"
            "s1*c23*c4 + c1*s4" "-s1*c23*s4 + c1*c4" "s1*s23"
            "-s23*c4"           "s23*s4"              "c23"])
fprintf('\n  ⁰T₄ = ⁰A₁ * ¹A₂ * ²A₃ * ³A₄\n')
fprintf('\nEuler ZYX\n  ⁰R₄ = Rz(yaw) * Ry(pitch) * Rx(roll)\n')
disp('Yaw   = atan2d(r21, r11)')
disp('Pitch = atan2d(-r31, hypot(r11, r21))')
disp('Roll  = atan2d(r32, r33)')
fprintf('\nHOME   |   q1 = q2 = q3 = q4 = 0°   |   mm, rad/s\n')
names = ["⁰A₁" "¹A₂" "²A₃" "³A₄"];
for i = 1:4
    show(names(i),A{i})
end
show('⁰T₄',T04)
show('J',J)
show('⁰R₄',R04)
fprintf('\nEuler ZYX (°)\n')
fprintf('   %13s   %13s   %13s\n','Yaw','Pitch','Roll')
fprintf('   %13.8f   %13.8f   %13.8f\n\n',yaw,pitch,roll)
end

function show(name,M)
% The base letter is in column 4 and the equals sign in column 7.
if strcmp(name,'J')
    fprintf('\n   J  =\n')
else
    fprintf('\n%5s =\n',char(name))
end
if isnumeric(M)
    M(abs(M)<0.5e-8) = 0;
    M = regexprep(compose('%13.8f',M),'0+$','');
    M = regexprep(M,'\.$','');
    widths = 13*ones(1,size(M,2));
else
    widths = [17 18 9 7];
    widths = max(widths(1:size(M,2)),max(strlength(M),[],1));
end
for i=1:size(M,1)
    line = '';
    for j=1:size(M,2)
        line = [line sprintf('   %-*s',widths(j),char(M(i,j)))]; %#ok<AGROW>
    end
    fprintf('%s\n',deblank(line))
end
end
