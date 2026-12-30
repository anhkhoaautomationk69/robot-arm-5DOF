function export_robot5_matrices
% Home CAD. Lengths in mm, angles in degrees, joint rates in rad/s.
q = zeros(1,4);
g = 0;
[T,Ti] = robot_arm_dh(q,g);
[J,Jt] = robot_arm_jacobian(q,g);
R = T(1:3,1:3);
yaw   = atan2d(R(2,1),R(1,1));
pitch = atan2d(-R(3,1),hypot(R(1,1),R(2,1)));
roll  = atan2d(R(3,2),R(3,3));

disp('CONG THUC TONG QUAT')
disp('Ai = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)')
disp('T0i = A1 * ... * Ai,  i = 1,...,4')
disp('T4_TCP = Tx(-0.0000495) * Ty(0.00000549)')
disp('T0_TCP = T04 * T4_TCP')
disp('R04 = R0_TCP = R01 * R12 * R23 * R34 = Rz(yaw) * Ry(pitch) * Rx(roll)')
disp('yaw = atan2(r21,r11), pitch = atan2(-r31,hypot(r11,r21)), roll = atan2(r32,r33)')
disp('Jv_i = s_i * cross(z_prev,p_TCP - p_prev),  Jw_i = s_i * z_prev')
disp('prev = i-1, s = +1, -1, -1, +1. All axes and origins in base frame.')
disp('J = vertcat(Jv,Jw),  Jt = vertcat(Jv,e4^T),  e4^T = 0 0 0 1')

fprintf('\nHOME    q1 = q2 = q3 = q4 = g = 0 deg\n')
B = eye(4);
for i = 1:4
    showMatrix(sprintf('A%d',i),B\Ti{i})
    B = Ti{i};
end
for i = 1:4
    showMatrix(sprintf('T0%d',i),Ti{i})
end
showMatrix('T4_TCP',Ti{4}\T)
showMatrix('T0_TCP',T)
showMatrix('R04',R)
showMatrix('J',J)
showMatrix('Jt',Jt)
showMatrix('Euler_ZYX_deg',[yaw pitch roll])
end

function showMatrix(name,M)
fprintf('\n%s =\n',name)
M(abs(M) < 0.5e-8) = 0;
fprintf([repmat('%15.8f',1,size(M,2)) '\n'],M.')
end
