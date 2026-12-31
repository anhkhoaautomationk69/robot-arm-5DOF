# Robot Arm 4 DOF · 5 servos

Cánh tay robot phân loại vật theo màu bằng webcam cố định và STM32F411CEU6 BlackPill. Bốn khớp quay J1–J4 định vị và xoay cổ tay. J5 điều khiển hai má kẹp thanh răng đối xứng. MATLAB dùng để kiểm tra động học, Python xử lý ảnh và STM32 lập quỹ đạo, phát PWM.

**Trạng thái** · Đã kiểm thử ngoại tuyến. Chưa xác nhận gắp thả trên phần cứng. Cấu hình mẫu khóa điều khiển tự động bằng `commissioned: false`.

[Động học](#dong-hoc) · [Đấu nối](#dau-noi) · [MATLAB](#matlab) · [Vision](#vision) · [STM32CubeIDE](#stm32cubeide) · [Kiểm thử](#kiem-thu)

![Robot năm servo ở tư thế Home, góc nhìn isometric](images/isometric.png)

<a id="dong-hoc"></a>
## Hệ trục và bảng DH

Gốc hệ 0 nằm trên mặt bàn tại trục đế. X hướng về phía trước, Y sang trái, Z lên trên. Các góc q1–q4 là độ lệch so với tư thế lắp Home. q3 là góc khuỷu tương đối. Góc nâng của cẳng tay bằng 2,524151° + q2 + q3.

![Sơ đồ hệ trục tại Home](DH_table/Robot5_Frames.png)

Bốn khâu quay dùng DH chuẩn theo thứ tự **Rz(θᵢ) → Tz(dᵢ) → Tx(aᵢ) → Rx(αᵢ)**. Góc tính bằng độ, chiều dài tính bằng mm.

![Bảng DH J1 đến J4 và đầu công tác J5 (TCP)](DH_table/Robot5_DH.png)

| Joint | Chức năng | θᵢ (°) | dᵢ (mm) | aᵢ (mm) | αᵢ (°) |
|---|---|---:|---:|---:|---:|
| J1 | Đế | q1 | 119.650001 | −0.000008314 | −90 |
| J2 | Vai | −114.106992392 − q2 | 0 | 110.000650724 | 0 |
| J3 | Khuỷu | −158.417158264 − q3 | 15.000030895 | −0.813166066 | 90 |
| J4 | Xoay cổ tay | 92.026467921 + q4 | 178.254832626 | 0 | 0 |
| **J5 (TCP)** | Đóng mở kẹp | 0 | 0 | 0 | 0 |

**J5 (TCP)** là dòng quy ước cho đầu công tác. Bốn giá trị 0 biểu diễn hệ dụng cụ danh nghĩa trùng hệ 4 trước khi hiệu chỉnh CAD. Chúng không phải góc điều khiển servo g. Từ hệ 4 đến tâm kẹp TCP, dịch cố định [−0.0000495, 0.00000549, 0] mm trong hệ 4 và giữ nguyên hướng. Góc g của servo J5 làm hai má trượt ngược chiều. Trong mô hình lý tưởng, tâm kẹp đứng yên khi g thay đổi nên chuỗi DH có bốn ma trận và Jacobian hình học có kích thước 6 × 4.

$$
{}^{0}T_{4} = {}^{0}A_{1}\,{}^{1}A_{2}\,{}^{2}A_{3}\,{}^{3}A_{4}
$$

$$
{}^{0}T_{\mathrm{TCP}} = {}^{0}T_{4}\,T_x(-0.0000495)\,T_y(0.00000549)
$$

Khe kẹp lý tưởng bằng `20.4 − 12πg/180` mm, với g tính bằng độ. Khe mở tại Home bằng 20,4 mm. Ở 16° khe còn khoảng 17,05 mm. Cần đo khe thực tế và lực kẹp trước khi chọn góc đóng cho vật mẫu.

### Kết quả tại Home

| Đại lượng | Giá trị khi q1 = q2 = q3 = q4 = g = 0° |
|---|---|
| Gốc hệ 4, XYZ (mm) | 133.117189 · 15.000031 · 228.719680 |
| Tâm kẹp TCP, XYZ (mm) | 133.117189 · 14.999981 · 228.719683 |
| Euler ZYX, yaw – pitch – roll (°) | 90.089284 · −2.024501 · 87.474272 |

Hướng được biểu diễn bằng Rz(yaw) Ry(pitch) Rx(roll). Góc roll Euler tại Home khác q4 vì còn có góc lắp đặt của các khâu. Độ chính xác số ở đây thuộc mô hình CAD.

[Ma trận tổng quát và kết quả Home](kinematics/Matrices.md) · [Ảnh kết quả MATLAB](kinematics/Kinematics_Matrix/) · [Bảng DH dạng SVG](DH_table/Robot5_DH.svg)

<a id="dau-noi"></a>
## Đấu nối STM32F411 và PCB V2.3

Trên **PCB**, đầu J1 cấp nguồn và đầu J2 mang năm nhóm chân servo. Trong **bảng động học**, J1–J5 là tên khớp. Mỗi nhóm trên J2 có thứ tự tín hiệu, +5 V, GND theo [robot_config.h](stm32%20cubeide/RobotArm_4DOF/Core/Inc/robot_config.h).

| Khớp | Servo | Kênh | Chân tín hiệu trên J2 | GPIO | PWM 50 Hz | Giới hạn phần mềm |
|---|---|---|---:|---|---|---|
| J1 | MG996R | M1 | 1 | PB5 | TIM3 CH2 | −90° đến 90° |
| J2 | MG996R | M2 | 4 | PB6 | TIM4 CH1 | −80° đến 30° |
| J3 | MG996R | M3 | 7 | PB7 | TIM4 CH2 | −50° đến 60° |
| J4 | MG90S | M4 | 10 | PB8 | TIM4 CH3 | −90° đến 90° |
| J5 (TCP) | MG90S | M5 | 13 | PB9 | TIM4 CH4 | 0° đến 56° |

[Sơ đồ nguyên lý](wiring%20diagram/schematic.png) · [Sơ đồ khối PC–camera–STM32](wiring%20diagram/block_diagram_pc_camera_stm32.png)

## MATLAB

Xem [hướng dẫn chạy ArmJaw và đánh giá quỹ đạo](kinematics/MOTION.md). Một cửa sổ hiển thị FK, IK, Jacobian và nội suy. Các phép kiểm tra khác ghi kết quả vào tệp.

Mở thư mục gốc của dự án và chạy trong Command Window.

~~~matlab
addpath('kinematics')
export_robot5_matrices
test_robot5
[T_TCP, DH, gap_mm] = DH_Robot5([0 0 0 0 0]);
~~~

[export_robot5_matrices.m](kinematics/export_robot5_matrices.m) in công thức, J tại gốc hệ 4, các ma trận tại Home và Euler ZYX. [DH_Robot5.m](kinematics/DH_Robot5.m) nhận năm giá trị [q1 q2 q3 q4 g], trả về tư thế TCP, bốn hàng DH và khe kẹp. [robot_arm_jacobian.m](kinematics/robot_arm_jacobian.m) tính vận tốc tại TCP với vận tốc khớp tính bằng rad/s.

## Vision

Dùng [Vision/sorter.py](Vision/sorter.py) với webcam 1280 × 720. Để xem thử trên Windows mà không mở cổng COM, chạy từ thư mục gốc của kho.

~~~powershell
cd Vision
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe sorter.py --scan
.\.venv\Scripts\python.exe sorter.py --camera 0
~~~

1. Chọn đúng chỉ số webcam. In [bàn cờ A4](Vision/Camera_A4_20mm.pdf) ở tỷ lệ 100% và đo lại cạnh ô. Làm theo [hướng dẫn hiệu chuẩn](Vision/Huong_dan_Sort6.md).
2. Dùng ít nhất 10 ảnh bàn cờ hợp lệ, 9 mốc để khớp homography RANSAC và 3 mốc kiểm tra độc lập. Các mốc nằm trên cùng mặt phẳng quan sát với mặt trên vật.
3. Đo vùng gắp, vị trí ô đặt, độ cao, bán kính vật và góc kẹp trong [station.json](Vision/station.json). Webcam đơn đo XY trên mặt phẳng hiệu chuẩn. Z lấy từ cấu hình.
4. Màu đỏ, xanh lá, xanh dương hoặc vàng quyết định ô đặt. Nhãn hình dạng bổ sung thông tin quan sát. Phần mềm lọc 7 khung liên tiếp, ghép vật một-một và hủy lệnh khi cảnh thay đổi trước khi gắp.

Bộ điều khiển thử các phương án hợp lệ và chọn chu trình có thời gian dự kiến ngắn nhất ở từng lượt. Sau DONE, camera so sánh vùng nguồn và đích. Chỉ thử lại khi cảnh nguồn giữ nguyên, đích trống và chưa vượt số lần thử. Kết quả không chắc chắn sẽ dừng chu trình.

## STM32CubeIDE

Đọc [quy trình Home CAD](stm32%20cubeide/RobotArm_4DOF/CAD_HOME.md) trước khi cấp nguồn servo. Bản này có thể phát xung Home sau khi khởi động nếu đã lưu hiệu chuẩn hợp lệ và bật Home tự động. Thời gian từng đoạn được điều chỉnh theo giới hạn jerk, độ vươn và Jacobian. Lỗi 13 báo tư thế quá gần kỳ dị.

Import [RobotArm_4DOF](stm32%20cubeide/RobotArm_4DOF/) bằng **Existing Projects into Workspace** trong STM32CubeIDE 1.18.0. Chọn cấu hình Debug và Build Project. Tên dự án 4DOF tương ứng với bốn khớp quay.

| Thành phần | Vai trò |
|---|---|
| [robot_kin.c](stm32%20cubeide/RobotArm_4DOF/Core/Src/robot_kin.c) | Động học thuận, động học nghịch, giới hạn khớp và khe kẹp |
| [robot_app.c](stm32%20cubeide/RobotArm_4DOF/Core/Src/robot_app.c) | Nội suy bậc 5, thời gian chuyển động, kiểm tra quỹ đạo và lệnh USB CDC |
| [robot_hw.c](stm32%20cubeide/RobotArm_4DOF/Core/Src/robot_hw.c) | Điều khiển PWM, giao tiếp và phần cứng |
| [Firmware BIN](stm32%20cubeide/firmware/RobotArm_4DOF.bin) | Bản biên dịch cho cấu hình STM32F411CEU6 của dự án |

Chu kỳ điều khiển 20 ms. Firmware kiểm tra 49 mẫu trên mỗi đoạn quỹ đạo. Kiểm tra va chạm dùng mô hình hình học gần đúng. Lệnh RDY kiểm tra trạng thái lệnh và xung, không đo trực tiếp góc servo.

<a id="kiem-thu"></a>
## Kiểm thử ngoại tuyến

Trong thư mục Vision, chạy các lệnh sau với môi trường đã cài thư viện.

~~~powershell
.\.venv\Scripts\python.exe test_calibration.py
.\.venv\Scripts\python.exe test_shapes.py
.\.venv\Scripts\python.exe test_sorter.py
~~~

[Mã mô phỏng firmware trên PC](Tests/test.c) kiểm tra FK/IK, giới hạn, chuyển động và giao thức. Các phép thử ảnh tổng hợp không kiểm chứng khả năng gắp thực tế. Trước khi cho robot chuyển động, kiểm tra chiều servo, giới hạn cơ khí, khoảng hở của bộ kẹp, nguồn cấp, vùng quét và phương án dừng phần cứng.

## References

1. K. M. Lynch and F. C. Park, [*Modern Robotics: Mechanics, Planning, and Control*](https://doi.org/10.1017/9781316661239). Cambridge University Press, 2017.
2. R. Hartley and A. Zisserman, [*Multiple View Geometry in Computer Vision*](https://doi.org/10.1017/CBO9780511811685), 2nd ed. Cambridge University Press, 2004.
3. J. Denavit and R. S. Hartenberg, “[A Kinematic Notation for Lower-Pair Mechanisms Based on Matrices](https://doi.org/10.1115/1.4011045),” *Journal of Applied Mechanics*, vol. 22, no. 2, pp. 215–221, 1955.
4. Z. Zhang, “[A Flexible New Technique for Camera Calibration](https://doi.org/10.1109/34.888718),” *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 22, no. 11, pp. 1330–1334, 2000.
5. M. A. Fischler and R. C. Bolles, “[Random Sample Consensus: A Paradigm for Model Fitting with Applications to Image Analysis and Automated Cartography](https://doi.org/10.1145/358669.358692),” *Communications of the ACM*, vol. 24, no. 6, pp. 381–395, 1981.
6. OpenCV, [*Camera Calibration and 3D Reconstruction*](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html), OpenCV 4.13.0 documentation.
7. MathWorks, [*eul2rotm — Convert Euler angles to rotation matrix*](https://uk.mathworks.com/help/robotics/ref/eul2rotm.html), MATLAB Robotics System Toolbox.
8. STMicroelectronics, [*STM32F411xC/E advanced Arm-based 32-bit MCUs*](https://www.st.com/resource/en/reference_manual/dm00119316-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf), reference manual RM0383.
