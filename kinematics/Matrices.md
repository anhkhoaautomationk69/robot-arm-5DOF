# Động học Robot 5 Servos

Chỉ số trên bên trái là hệ quy chiếu. Chỉ số dưới bên phải là hệ được biểu diễn. Ví dụ ${}^{0}T_{4}$ biến đổi tọa độ từ hệ 4 sang hệ 0.

Chạy [export_robot5_matrices](export_robot5_matrices.m) trong thư mục kinematics để xem kết quả Home trong Command Window. Hàm chạy độc lập. [base_world](base_world.m) đổi tọa độ từ hệ đế sang hệ CAD, đơn vị mm.

## Ma trận DH chuẩn

Đặt $c_i=\cos\theta_i$, $s_i=\sin\theta_i$, $C_\alpha=\cos\alpha_i$ và $S_\alpha=\sin\alpha_i$.

$$
{}^{i-1}A_{i} =
\begin{matrix}
c_{i} & -s_{i}\,C_{\alpha} & s_{i}\,S_{\alpha} & a_{i}\,c_{i} \\
s_{i} & c_{i}\,C_{\alpha} & -c_{i}\,S_{\alpha} & a_{i}\,s_{i} \\
0 & S_{\alpha} & C_{\alpha} & d_{i} \\
0 & 0 & 0 & 1
\end{matrix}
$$

## Ma trận từng khâu và ma trận tích lũy

Dùng [bảng DH](../README.md) với $c_{23}=\cos(\theta_2+\theta_3)$ và $s_{23}=\sin(\theta_2+\theta_3)$.

$$
\begin{aligned}
r_2 &= a_1+a_2c_2 & r_3 &= r_2+a_3c_{23} & r_4 &= r_3+d_4s_{23}\\
z_3 &= d_1-a_2s_2-a_3s_{23} & z_4 &= z_3+d_4c_{23}
\end{aligned}
$$

$$
{}^{0}T_{4}={}^{0}A_{1}{}^{1}A_{2}{}^{2}A_{3}{}^{3}A_{4}
$$

$$
{}^{0}A_{1} =
\begin{matrix}
c_{1} & 0 & -s_{1} & a_{1}\,c_{1} \\
s_{1} & 0 & c_{1} & a_{1}\,s_{1} \\
0 & -1 & 0 & d_{1} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{1}A_{2} =
\begin{matrix}
c_{2} & -s_{2} & 0 & a_{2}\,c_{2} \\
s_{2} & c_{2} & 0 & a_{2}\,s_{2} \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{2}A_{3} =
\begin{matrix}
c_{3} & 0 & s_{3} & a_{3}\,c_{3} \\
s_{3} & 0 & -c_{3} & a_{3}\,s_{3} \\
0 & 1 & 0 & d_{3} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{3}A_{4} =
\begin{matrix}
c_{4} & -s_{4} & 0 & 0 \\
s_{4} & c_{4} & 0 & 0 \\
0 & 0 & 1 & d_{4} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{1} =
\begin{matrix}
c_{1} & 0 & -s_{1} & a_{1}\,c_{1} \\
s_{1} & 0 & c_{1} & a_{1}\,s_{1} \\
0 & -1 & 0 & d_{1} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{2} =
\begin{matrix}
c_{1}\,c_{2} & -c_{1}\,s_{2} & -s_{1} & r_{2}\,c_{1} \\
s_{1}\,c_{2} & -s_{1}\,s_{2} & c_{1} & r_{2}\,s_{1} \\
-s_{2} & -c_{2} & 0 & d_{1}-a_{2}\,s_{2} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{3} =
\begin{matrix}
c_{1}\,c_{23} & -s_{1} & c_{1}\,s_{23} & r_{3}\,c_{1}-d_{3}\,s_{1} \\
s_{1}\,c_{23} & c_{1} & s_{1}\,s_{23} & r_{3}\,s_{1}+d_{3}\,c_{1} \\
-s_{23} & 0 & c_{23} & z_{3} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{4} =
\begin{matrix}
c_{1}\,c_{23}\,c_{4}-s_{1}\,s_{4} & -c_{1}\,c_{23}\,s_{4}-s_{1}\,c_{4} & c_{1}\,s_{23} & r_{4}\,c_{1}-d_{3}\,s_{1} \\
s_{1}\,c_{23}\,c_{4}+c_{1}\,s_{4} & -s_{1}\,c_{23}\,s_{4}+c_{1}\,c_{4} & s_{1}\,s_{23} & r_{4}\,s_{1}+d_{3}\,c_{1} \\
-s_{23}\,c_{4} & s_{23}\,s_{4} & c_{23} & z_{4} \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}R_{4} =
\begin{matrix}
c_{1}\,c_{23}\,c_{4}-s_{1}\,s_{4} & -c_{1}\,c_{23}\,s_{4}-s_{1}\,c_{4} & c_{1}\,s_{23} \\
s_{1}\,c_{23}\,c_{4}+c_{1}\,s_{4} & -s_{1}\,c_{23}\,s_{4}+c_{1}\,c_{4} & s_{1}\,s_{23} \\
-s_{23}\,c_{4} & s_{23}\,s_{4} & c_{23}
\end{matrix}
$$

## Jacobian hình học tại gốc hệ 4

Ba hàng đầu biểu diễn vận tốc dài (mm/s), ba hàng cuối biểu diễn vận tốc góc (rad/s). Khớp 4 quay quanh trục đi qua gốc hệ 4 nên ba phần tử đầu của cột 4 bằng 0. Ký hiệu $r_3'$ tương ứng với r3 trong Command Window.

$$
\begin{aligned}
r_3' &= a_3 c_{23}+d_4 s_{23} & h_3 &= d_4 c_{23}-a_3 s_{23}\\
r &= a_1+a_2 c_2+r_3' & h &= h_3-a_2 s_2
\end{aligned}
$$

$$
J =
\begin{matrix}
-r s_1-d_3 c_1 & -h c_1 & -h_3 c_1 & 0\\
r c_1-d_3 s_1 & -h s_1 & -h_3 s_1 & 0\\
0 & r-a_1 & r_3' & 0\\
0 & s_1 & s_1 & c_1 s_{23}\\
0 & -c_1 & -c_1 & s_1 s_{23}\\
1 & 0 & 0 & c_{23}
\end{matrix}
$$

## Euler ZYX

Với $r_{ij}$ là phần tử hàng $i$, cột $j$ của ma trận quay từ hệ 4 về hệ 0, dùng phép nhân $R = R_z(\psi) R_y(\theta) R_x(\phi)$ trên vectơ cột. Các công thức dưới đây dùng độ và áp dụng khi $r_{11}^2 + r_{21}^2 > 0$.

| Góc | Công thức MATLAB | Home (°) |
|---|---|---:|
| Yaw $\psi$ | `atan2d(r21, r11)` | 90.08928380 |
| Pitch $\theta$ | `atan2d(-r31, hypot(r11, r21))` | −2.02450092 |
| Roll $\phi$ | `atan2d(r32, r33)` | 87.47427179 |

Tại điểm kỳ dị (pitch bằng ±90°), yaw và roll không xác định riêng rẽ. Roll Euler mô tả hướng hệ 4 trong hệ đế, khác với góc khớp q4.

## Home

Độ dài tính bằng mm. Các giá trị được làm tròn đến 8 chữ số thập phân.

$$
{}^{0}A_{1} =
\begin{matrix}
1 & 0 & 0 & -0.00000831 \\
0 & 0 & 1 & 0 \\
0 & -1 & 0 & 119.650001 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{1}A_{2} =
\begin{matrix}
-0.40844186 & 0.91278434 & 0 & -44.92887037 \\
-0.91278434 & -0.40844186 & 0 & -100.40687112 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{2}A_{3} =
\begin{matrix}
-0.92988669 & 0 & -0.3678461 & 0.7561523 \\
-0.3678461 & 0 & 0.92988669 & 0.29911996 \\
0 & 1 & 0 & 15.0000309 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{3}A_{4} =
\begin{matrix}
-0.03536116 & -0.9993746 & 0 & 0 \\
0.9993746 & -0.03536116 & 0 & 0 \\
0 & 0 & 1 & 178.25483263 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{1} =
\begin{matrix}
1 & 0 & 0 & -0.00000831 \\
0 & 0 & 1 & 0 \\
0 & -1 & 0 & 119.650001 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{2} =
\begin{matrix}
-0.40844186 & 0.91278434 & 0 & -44.92887868 \\
0 & 0 & 1 & 0 \\
0.91278434 & 0.40844186 & 0 & 220.05687212 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{3} =
\begin{matrix}
0.04404049 & 0 & 0.99902975 & -44.96469091 \\
0 & 1 & 0 & 15.0000309 \\
-0.99902975 & 0 & 0.04404049 & 220.8692492 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}T_{4} =
\begin{matrix}
-0.00155732 & -0.04401295 & 0.99902975 & 133.11718941 \\
0.9993746 & -0.03536116 & 0 & 15.0000309 \\
0.03532685 & 0.99840495 & 0.04404049 & 228.71967951 \\
0 & 0 & 0 & 1
\end{matrix}
$$

$$
{}^{0}R_{4} =
\begin{matrix}
-0.00155732 & -0.04401295 & 0.99902975 \\
0.9993746 & -0.03536116 & 0 \\
0.03532685 & 0.99840495 & 0.04404049
\end{matrix}
$$

$$
J =
\begin{matrix}
-15.00003090 & -109.06967851 & -8.66280740 & 0\\
133.11718941 & 0 & 0 & 0\\
0 & 133.11719772 & 178.04606809 & 0\\
0 & 0 & 0 & 0.99902975\\
0 & -1 & -1 & 0\\
1 & 0 & 0 & 0.04404049
\end{matrix}
$$

$$
(\psi,\theta,\phi)=(90.08928380^\circ,-2.02450092^\circ,87.47427179^\circ)
$$
