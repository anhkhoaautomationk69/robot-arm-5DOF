# Đấu nối Full Robot • PCB V2.3

J1 là đầu nguồn, chân 1 nối +5V_SERVO và chân 2 nối GND. Các ký hiệu khớp 1–5 trong phần mềm tương ứng M1–M5, cùng nằm trên J2. Đối chiếu theo số chân trên PCB, không dựa vào màu dây.

| Khớp | Nhóm | Servo theo CAD | U1 | STM32 | Timer | J2 tín hiệu / +5V / GND |
|---|---|---|---|---|---|---|
| 1 Đế | M1 | MG996R | 13 | PB5 | TIM3_CH2 | 1 / 2 / 3 |
| 2 Vai | M2 | MG996R | 14 | PB6 | TIM4_CH1 | 4 / 5 / 6 |
| 3 Khuỷu | M3 | MG996R | 15 | PB7 | TIM4_CH2 | 7 / 8 / 9 |
| 4 Xoay cổ tay | M4 | MG90S | 16 | PB8 | TIM4_CH3 | 10 / 11 / 12 |
| 5 Kẹp | M5 | MG90S | 17 | PB9 | TIM4_CH4 | 13 / 14 / 15 |

## J2 nhìn từ mặt linh kiện, xoay bo để J1 ở bên phải

| Hàng | Trái | Giữa | Phải |
|---|---|---|---|
| Trên | M1 S + − | M2 S + − | M3 S + − |
| Dưới | M4 S + − | M5 S + − | Trống |

Đã đối chiếu tên chân SchDoc và net của từng pad PcbDoc. Tài liệu V2.3 ghi M3 là vai phụ. Bản lắp mới sử dụng kênh này cho khuỷu tương đối. Gửi MAP qua USB CDC, kết thúc bằng xuống dòng, để xem bảng kênh mà không thay đổi trạng thái servo. Lệnh này không tự nhận diện dây đang cắm hay xác minh chiều quay cơ khí.
