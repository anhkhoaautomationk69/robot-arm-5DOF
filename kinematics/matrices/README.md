# Full Robot 5 Servos · MATLAB

Các ma trận số dùng tư thế Home trong hệ đế, đơn vị mm. T = A₁ A₂ A₃ A₄ T₄,TCP. Tải [home.mat](home.mat) để dùng giá trị đầy đủ. Từ thư mục gốc chạy `addpath('kinematics'); export_robot5_matrices` để xem công thức và ma trận tại Home trong Command Window. Lệnh này giữ nguyên các ảnh bên dưới.

Trong J(q), p là tâm kẹp, S và E là gốc hệ 1 và 2, n là trục z của hệ 4, d là vectơ từ gốc hệ 4 đến p. Tất cả được biểu diễn trong hệ đế. Với u = [cos(q1), sin(q1), 0]ᵀ và K là S hoặc E, rK = uᵀ(p − K) và zK = pz − Kz. Cột 4 dùng tích có hướng n × d. Hàng cuối Jt trả về tốc độ q4.

### Rotation R

![Rotation R](rotation.png)

### Transformation T

![Transformation T](transformation.png)

### Biến đổi từng khâu A₁–A₄

![Biến đổi từng khâu A₁–A₄](link_transformations.png)

### Biến đổi từ đế đến từng khâu

![Biến đổi từ đế đến từng khâu](base_to_links.png)

### Từ khâu 4 đến TCP

![Từ khâu 4 đến TCP](tool.png)

### Jacobian hình học 6×4

![Jacobian hình học 6×4](jacobian.png)

### Jacobian tổng quát J(q)

![Jacobian tổng quát J(q)](jacobian_general.png)

### Jacobian tác vụ 4×4

![Jacobian tác vụ 4×4](task_jacobian.png)

### Euler ZYX

![Euler ZYX](euler_zyx.png)
