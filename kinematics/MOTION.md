# Chuyển động Robot 5 servo

Trong MATLAB R2025a, đặt Current Folder tại thư mục chứa ArmJaw.slx. Giữ các tệp STEP cùng thư mục. Chọn từng lệnh riêng.

| Lệnh | Mục đích |
|---|---|
| `armjaw_cycle(1,1)` | Chạy ArmJaw một chu kỳ, từng khớp J1 đến J5 nối tiếp |
| `armjaw_cycle(Inf,2)` | Lặp đến khi bấm Stop, tốc độ phát hình 2× |
| `armjaw_workspace(10,5000)` | Đánh giá lưới 10° bổ sung 5000 mẫu ngẫu nhiên và quét J5 |
| `pick_live` | Chuyển vật theo quỹ đạo đặt trước trên ArmPickLive |
| `MoRobot` | Kiểm tra động học, Vision ngoại tuyến và các tư thế tĩnh ArmPose |
| `test_pick_all` | Chạy bộ kiểm tra và đối chiếu với spline bậc ba |

Để chỉ tính quỹ đạo và xem bốn đồ thị trong MATLAB, chạy

```matlab
addpath(fullfile(pwd,'Robot5_Evaluation','Robot5_Evaluation'))
out = run_robot5_evaluation(false);
```

Đồ thị dùng tín hiệu lệnh. FK so sánh DH và công thức rút gọn. IK tái dựng vị trí với góc cổ tay đã biết. Jacobian dùng ba cột tịnh tiến J1–J3. Nội suy hiển thị lệnh góc J1–J5. Bài quét vùng làm việc dùng sai số Jacobian so với sai phân trung tâm. Các mẫu lưới không bao phủ mọi trạng thái liên tục. Khi chạy bộ đầy đủ, xem metrics.csv và motion.mat trong thư mục kết quả. Vision ngoại tuyến cần các gói trong Robot5_Evaluation/Robot5_Evaluation/Vision/requirements.txt.

## Quy tắc chung của MATLAB và STM32

- Ước lượng độ gần kỳ dị bằng nghịch đảo tích chuẩn Frobenius của Jacobian vị trí và ma trận nghịch đảo. Từ chối dưới 0,010. Giảm tốc trong khoảng 0,010 đến 0,060. Bộ lập kế hoạch chưa tự tìm đường vòng.
- Giới hạn jerk tham khảo J1–J5 là 1000, 700, 800, 1200, 1000 độ/s³. Nội suy bậc năm nghỉ ở hai đầu dùng cực trị giải tích và các đoạn cong được kiểm tra thêm bằng sai phân trên 49 mẫu. MATLAB kiểm tra lại tín hiệu lệnh cách nhau 20 ms. Không bảo đảm jerk thực tế của servo.
- Dùng hệ số tốc độ nhỏ nhất trên từng đoạn. Độ vươn ngang từ 150 đến 280 mm làm giảm tốc tối đa 25%. Hệ số dựa trên mô hình hình học, chưa đo tải.
- Bước chuyển vật số 5 nối mượt hai đoạn khớp quanh điểm trung gian với độ lệch J3 tối đa 6°. Dừng tại gắp và thả. ArmJaw thử từng khớp nên giữ vận tốc và gia tốc bằng 0 tại ranh giới, không chèn thời gian chờ.

Thông số nằm trong r5_timing.m, r5_plan.m và robot_config.h. MATLAB dùng Home danh định và F=1. Firmware dùng hiệu chuẩn đã lưu và tính số thực đơn chính xác nên thời gian làm tròn có thể khác. Các ngưỡng cần được xác minh trên cơ cấu thực. Mô hình vật di chuyển theo lệnh không xác nhận lực kẹp hoặc phản hồi vị trí.
