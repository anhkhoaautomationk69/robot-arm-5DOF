# Robot Arm 4 DOF • Full Robot 5 Servos

Cánh tay 4 khớp quay và một servo kẹp thanh răng. Ba MG996R điều khiển đế, vai và khuỷu. Hai MG90S xoay cổ tay và đóng mở kẹp. STM32F411CEU6 điều khiển PWM 50 Hz. Máy tính dùng một webcam cố định để phân loại bốn màu trên cùng mặt phẳng.

![Sơ đồ Home nhìn từ bên](robot_arm/home.svg)

**Trạng thái kiểm thử** — Build Debug STM32CubeIDE 1.18.0 đạt 0 lỗi, 0 cảnh báo. Đã kiểm tra động học và giao thức trên PC với ảnh tổng hợp. Chưa kiểm chứng gắp vật thật. Mặc định không tự cấp xung khi khởi động và ứng dụng camera khóa chế độ điều khiển.

## Bắt đầu

| Nội dung | Mở từ thư mục gốc |
|---|---|
| SolidWorks 2024 | [Bản lắp và 15 chi tiết](robot_arm/). Giữ các file cùng thư mục, mở Full Robot - 5 Servos.SLDASM |
| MATLAB | [Hàm động học](kinematics/) và [mô hình Simscape](Simscape/). Chạy các lệnh bên dưới |
| PCB V2.3 | [Bảng đấu dây, sơ đồ Altium và Gerber](wiring%20diagram/). J1 là nguồn. M1–M5 nằm trên J2 |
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
addpath('kinematics','Simscape')
test_robot5
[T,Ti,P,Tw] = robot_arm_dh([0 0 0 0],0);
[q,ok,info] = robot_arm_ik(T,0);
[J,Jt] = robot_arm_jacobian(q,0);
run('Simscape/MoRobot.m')
~~~

J biến đổi vận tốc khớp rad/s sang tốc độ dài mm/s và tốc độ góc rad/s. Jt dùng ba thành phần vận tốc TCP và tốc độ roll. IK dùng nhánh khuỷu trên, cùng quy ước với firmware. robot_arm_q_ok kiểm tra góc và độ cao, còn kiểm tra vật cản chạy trong firmware.

## Mô hình và giới hạn thực tế

ArmJaw.xml đã thay sáu Lock không được hỗ trợ bằng các cặp mặt phẳng, sửa định vị bánh răng và giải phóng hai thanh trượt khỏi ràng buộc định tâm. ArmPose.slx đặt tư thế hai má theo một lệnh góc kẹp. Xuất trực tiếp từ CAD có thể xuất hiện lại cảnh báo Width1 và Lock1–6. Tư thế Home trong Simscape lấy từ bản xuất khi lắp. Tệp SLDASM là phiên bản đã lưu trên đĩa. Cần kiểm tra lại tư thế nếu đã kéo các khớp. Chưa xử lý hết giao thoa hình học giữa cụm răng và nắp.

Sort6 lọc trung vị 7 khung hình, khử méo và ước lượng homography bằng RANSAC. Máy tính hỏi thời gian bằng EST và chọn chu trình hợp lệ nhanh nhất ở mỗi lượt. Firmware kiểm tra 49 mẫu mỗi đoạn, nội suy Quintic có giới hạn tốc độ và gia tốc. Sau DONE, camera đối chiếu nguồn và đích trước khi gắp vật tiếp theo. Chỉ thử lại khi vật còn ở nguồn và đích vẫn trống.

Trước khi cấp chuyển động, đo lại giới hạn servo, chiều xung, kích thước vật cản, độ cao gắp, tâm khay và các điểm hiệu chuẩn. Các thông số station.json chỉ là ví dụ. Bộ kiểm tra va chạm dùng hình học gần đúng và không phát hiện người đi vào vùng quét.
