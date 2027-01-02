# Hiệu chỉnh bằng bàn cờ và gắp thả tự động

Áp dụng cho phôi 20 × 20 × 50 mm dựng đứng, bệ phẳng cao 70 mm so với mặt đặt đế. Mới kiểm chứng trên mô phỏng, chưa xác nhận trên phần cứng.

Gốc tọa độ là tâm trục đế. X ra phía trước, Y sang trái, đơn vị mm. Đế, bệ và webcam phải cố định. Xê dịch một trong ba thì làm lại bước 2.

Chạy trong thư mục `Vision`. Đổi số sau `--camera` theo kết quả `--scan`.

## 1. Chụp bàn cờ
In `Camera_A4_20mm.pdf` ở tỷ lệ 100%, đo lại ô 20 mm, dán lên bìa phẳng. Nghiêng nhiều hướng, bấm `C` 15–20 lần, `Q` để thoát.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --scan
.\.venv\Scripts\python.exe sorter.py --camera 0
~~~

## 2. Khớp camera với robot
Đưa tay robot ra khỏi khung hình. Đặt bàn cờ phẳng trên bệ, tâm tại X = 190, Y = 15, cạnh dài theo chiều trái – phải. Nhãn ROBOT phải nằm về phía đế, nếu ngược thì bấm `R`. Bấm `Enter` để lưu `camera.npz`.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --camera 0 --board boards
~~~

## 3. Lưu điểm đặt theo màu
Bấm chuột lên phôi màu đặt tại chỗ cần thả, hoặc bấm 1–4 chọn màu rồi bấm lên mặt bệ. `U` bỏ điểm cuối, `C` xóa màu đang chọn, `Enter` lưu. Nên chọn điểm cách tâm đế khoảng 200 mm để phôi được đặt thẳng.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --camera 0 --teach
~~~

## 4. Chỉ thử, không gắp
Nạp firmware cùng phiên bản, lưu Home và đóng terminal COM trước. Bấm `T` để robot chỉ vào phôi từ phía trên. Nếu luôn lệch cùng một hướng, điền bù vào `robot_offset` trong `station.json`.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --camera 0 --port COM8 --hover
~~~

## 5. Chạy tự động
Chỉ đổi `commissioned` thành `true` khi bước 4 đã đúng. `Space` bắt đầu, `ESC` dừng. Bỏ `--auto` để xác nhận từng bước bằng phím số.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --camera 0 --port COM8 --auto
~~~

- Phôi lệch góc quá nhiều sẽ hiện `ROTATE`. Các phôi nên cách nhau ít nhất 80 mm.
- Sau khi chuyển đi, camera kiểm tra phôi còn ở chỗ cũ hay không. Còn thì robot LOCK, không thả. Không có cảm biến lực kẹp.
- Khi LOCK: `R`, `H` để nâng thẳng rồi về Home với kẹp giữ nguyên, đỡ phôi, `0` để kẹp về khe Home.
- `J` ngắt riêng servo kẹp khi bị kẹt, phôi có thể rơi.

## Đổi cỡ phôi
Sửa `pick_z`, `object_top`, `grip` trong `station.json` và J5 trong `robot_config.h`. Đổi chiều cao phôi hoặc bệ thì làm lại bước 2, không cần chụp lại bước 1.
