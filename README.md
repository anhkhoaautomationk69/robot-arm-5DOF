# Robot Arm 4 DOF • Full Robot 5 Servos

Cánh tay 4 khớp quay và một servo kẹp thanh răng. Ba MG996R điều khiển đế, vai và khuỷu. Hai MG90S xoay cổ tay và đóng mở kẹp. STM32F411CEU6 điều khiển PWM 50 Hz. Máy tính dùng một webcam cố định để phân loại bốn màu trên cùng mặt phẳng.

## Robot ở tư thế Home

[![Full Robot 5 Servos – hình chiếu Isometric từ SolidWorks](images/isometric.png)](images/isometric.png)

## Sơ đồ nguyên lý PCB V2.3

[![Sơ đồ nguồn, BlackPill và năm kênh PWM](wiring%20diagram/schematic_v23_annotated.png)](wiring%20diagram/schematic_v23_annotated.png)

[Sơ đồ gốc](wiring%20diagram/schematic.png) · [Sơ đồ khối](wiring%20diagram/block_diagram_pc_camera_stm32.png)

**Trạng thái kiểm thử** — Build Debug STM32CubeIDE 1.18.0 đạt 0 lỗi, 0 cảnh báo. Đã kiểm tra động học và giao thức trên PC với ảnh tổng hợp. Chưa kiểm chứng gắp vật thật. Mặc định không tự cấp xung khi khởi động và ứng dụng camera khóa chế độ điều khiển.

## Bắt đầu

| Nội dung | Mở từ thư mục gốc |
|---|---|
| SolidWorks 2024 | [Isometric](images/isometric.png) · [Ảnh chụp bản lắp](robot_arm/) |
| MATLAB | [Hàm động học](kinematics/) và [ma trận PNG](kinematics/matrices/). Chạy các lệnh bên dưới |
| PCB V2.3 | [Sơ đồ nguyên lý và sơ đồ khối](wiring%20diagram/). J1 là nguồn. M1–M5 nằm trên J2 |
| STM32 | Import [RobotArm_4DOF](stm32%20cubeide/RobotArm_4DOF/) bằng Existing Projects into Workspace. [File BIN](stm32%20cubeide/firmware/RobotArm_4DOF.bin) dùng địa chỉ 0x08000000 trên F411CE |
| Webcam | [Hướng dẫn Sort6](stm32%20cubeide/RobotArm_4DOF/Vision/Huong_dan_Sort6.md) và [bàn cờ A4](stm32%20cubeide/RobotArm_4DOF/Vision/Camera_A4_20mm.pdf) |
| Kiểm thử | [Mã C giả lập và nhật ký](Tests/). Các bài thử Python nằm trong Vision |

## Hệ trục và động học

Gốc tại giao điểm trục đế với mặt bàn, X ra trước, Y sang trái, Z hướng lên. Các góc là độ lệch so với tư thế lắp Home. q3 là góc khuỷu tương đối. Góc nâng cẳng tay bằng 2,524151° + q2 + q3. q4 xoay quanh trục dọc cẳng tay. Dùng DH chuẩn theo thứ tự Rz, Tz, Tx, Rx.

| Khớp | θ (°) | d (mm) | a (mm) | α (°) |
|---|---:|---:|---:|---:|
| Đế | q1 | 119.650001 | −0.000008314 | −90 |
| Vai | −114.106992392 − q2 | 0 | 110.000650724 | 0 |
| Khuỷu | −158.417158264 − q3 | 15.000030895 | −0.813166066 | 90 |
| Cổ tay | 92.026467921 + q4 | 178.254832626 | 0 | 0 |

Dịch thêm [−0.0000495, 0.00000549, 0] mm trong hệ 4 để đến TCP. Bánh răng 12 răng, bán kính chia danh nghĩa 6 mm. Khe lý tưởng bằng 20.4 − 12πg/180 mm. Hai má đi ngược chiều, tâm kẹp đứng yên khi đổi g. Giới hạn phần mềm ban đầu cho [q1 q2 q3 q4 g] là [−90 −80 −50 −90 0] đến [90 30 60 90 56] độ.

~~~matlab
addpath('kinematics')
export_robot5_matrices
~~~

J biến đổi vận tốc khớp rad/s sang tốc độ dài mm/s và tốc độ góc rad/s. Jt dùng ba thành phần vận tốc TCP và tốc độ roll. IK dùng nhánh khuỷu trên, cùng quy ước với firmware. robot_arm_q_ok kiểm tra góc và độ cao, còn kiểm tra vật cản chạy trong firmware.

## Ma trận MATLAB tại Home

Hàm `export_robot5_matrices` in từng phần tử của ma trận tổng quát rồi in giá trị tại Home trong Command Window. [Xem ma trận DH chuẩn và toàn bộ công thức](kinematics/Matrices.md). Cửa sổ Robot 5 trong MATLAB xếp hai chỉ số nhỏ sát bên phải ký hiệu, ví dụ $T^{0}_{4}$. Command Window dùng nhãn một dòng. Có thể tải [Home.html](kinematics/Home.html) và mở bằng trình duyệt để xem ngoại tuyến. [Xem bản in MATLAB](kinematics/Home.txt). $T^{0}_{\mathrm{TCP}}$ và $J^{0}_{\mathrm{TCP}}$ đã tính độ lệch tâm kẹp. T4_TCP và Jt chỉ có trong bộ ảnh tham khảo. Chạy riêng `test_robot5` nếu cần kiểm thử nhiều tư thế.

Với q = [0, 0, 0, 0]° và g = 0°, tâm kẹp trong hệ đế là **[133.117189, 14.999981, 228.719683] mm**. Servo kẹp thay đổi khe hở, không tạo thêm cột trong Jacobian của tâm kẹp.

- [Rotation R](kinematics/matrices/rotation.png)
- [Transformation T](kinematics/matrices/transformation.png)
- [Biến đổi từng khâu A₁–A₄](kinematics/matrices/link_transformations.png)
- [Biến đổi từ đế đến từng khâu](kinematics/matrices/base_to_links.png)
- [Từ khâu 4 đến TCP](kinematics/matrices/tool.png)
- [Jacobian hình học 6×4](kinematics/matrices/jacobian.png)
- [Jacobian tổng quát J(q)](kinematics/matrices/jacobian_general.png)
- [Jacobian tác vụ 4×4](kinematics/matrices/task_jacobian.png)
- [Euler ZYX](kinematics/matrices/euler_zyx.png)

**Euler ZYX** dùng R = Rz(yaw) Ry(pitch) Rx(roll) với vectơ cột. Tại Home, ba góc lần lượt là 90.089284°, −2.024501° và 87.474272°. Cả ZYX và ZYZ đều khôi phục R với sai số Frobenius dưới 3×10⁻¹⁶. Hệ số |cos(pitch)| của ZYX bằng 0.9994, nhỉnh hơn |sin(β)| của ZYZ bằng 0.9990. Cả hai đều xa điểm kỳ dị tại Home. Roll Euler khác góc khớp q4.

[Xem toàn bộ ảnh và ký hiệu](kinematics/matrices/) · [Dữ liệu chưa làm tròn](kinematics/matrices/home.mat) · [Mã MATLAB tại Home](kinematics/export_robot5_matrices.m)

## Mô hình và giới hạn thực tế

Mô hình CAD còn giao thoa hình học giữa cụm răng và nắp. Cần kiểm tra lại tư thế lắp và khoảng hở trên robot thật.

Sort6 lọc trung vị 7 khung hình, khử méo và ước lượng homography bằng RANSAC. Máy tính hỏi thời gian bằng EST và chọn chu trình hợp lệ nhanh nhất ở mỗi lượt. Firmware kiểm tra 49 mẫu mỗi đoạn, nội suy Quintic có giới hạn tốc độ và gia tốc. Sau DONE, camera đối chiếu nguồn và đích trước khi gắp vật tiếp theo. Chỉ thử lại khi vật còn ở nguồn và đích vẫn trống.

Trước khi cấp chuyển động, đo lại giới hạn servo, chiều xung, kích thước vật cản, độ cao gắp, tâm khay và các điểm hiệu chuẩn. Các thông số station.json chỉ là ví dụ. Bộ kiểm tra va chạm dùng hình học gần đúng và không phát hiện người đi vào vùng quét.
