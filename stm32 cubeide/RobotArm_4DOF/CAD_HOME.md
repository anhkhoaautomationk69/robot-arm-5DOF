# RobotArm 5 servo — Home CAD

## Mốc cơ khí
Xem [ảnh CAD](https://github.com/anhkhoaautomationk69/robot-arm-5DOF/blob/main/images/isometric.png). Đế hướng +X, tay trên nghiêng 114,107° tính từ +X và cẳng tay gần ngang, nâng 2,524° so với phương ngang. Cổ tay khớp hướng của hai má kẹp trên CAD. Khe mở 20,4 mm. TCP mô hình (133,117 / 15,000 / 228,720) mm. Các góc DH không phải góc lệnh servo. Không nhập chúng vào J hoặc C.

## Căn một lần
1. Build Project trong CubeIDE và nạp firmware. Trước khi nạp, đỡ cánh tay và ngắt nguồn servo. Giữ bộ nhớ cấu hình ở sector cuối nếu đã lưu Home. Xóa toàn chip sẽ xóa cấu hình.
2. Gửi CAD và K qua USB CDC. Khi chưa có Home được xác nhận, CAD AUTO OFF và không phát xung khi khởi động. K hiển thị các mốc cũ. Không dùng Z để khôi phục Home đã lưu vì Z đặt lại 1500 µs.
3. Căn vị trí lắp tay đòn lúc đã ngắt điện. Không ép trục servo bằng tay. Chỉ bật lại khi các khớp đã gần mốc đang lưu, không tải, đế cố định, không vướng dây và có thể ngắt nguồn. A kích hoạt cả 5 servo theo các mốc hiện có. Nếu chưa biết tư thế ứng với mốc cũ, cần kiểm tra từng servo khi tháo tải trước khi ghép cơ cấu.
4. Khi đã bật và dừng, có thể dùng U k us để tinh chỉnh từng xung nhỏ theo số đo thực. U thay đổi PWM trực tiếp, bỏ qua nội suy và kiểm tra va chạm. CAD đọc 5 xung đang phát. Sau U, dấu ? vẫn là trạng thái tính toán cũ. Chưa chạy H, J, G, P hoặc Vision cho đến khi đã khớp Home.
5. Sau khi xác nhận bằng đo thực tế cả 5 khớp đúng CAD, gửi CAD SAVE -1 một lần. Firmware lấy 5 xung hiện tại làm mốc 0, đặt chiều J5 là -1 vì lúc dir=+1 tăng g đã làm mở kẹp, ghi và đọc lại toàn bộ cấu hình Flash. Không thay đổi xung ngay lúc lưu. Lệnh CAD SAVE giữ nguyên chiều đang cài. CAD SAVE +1 dành cho cơ cấu chiều ngược lại. Chỉ dùng một trong các lệnh này.
6. Cần thấy OK CAD HOME SAVED. Gửi CAD để xem AUTO ON và K kiểm tra chiều cùng tâm mới. Thử lại chiều và đo hành trình thực trước khi dùng tự động. Mốc mới có thể làm giảm hành trình sử dụng được. Firmware vẫn kiểm tra PWM trong quỹ đạo.

## Khởi động
Khi có cấu hình hợp lệ, bo đợi 3 giây, sau đó gửi PWM Home từng servo cách 150 ms. Đây là mốc lệnh tuyệt đối. Không có encoder đọc vị trí ban đầu, không thể bảo đảm chuyển động chậm từ một tư thế bất kỳ. Luôn để gần Home và vùng quét trống trước khi cấp nguồn. Không tự khởi động pick and place.

- Giữ KEY từ trước khi reset qua thời gian chờ hoặc gửi S trong 3 giây để hủy lần này. Sau khi đã bật, KEY có chức năng chạy chương trình cũ. S chỉ dừng quỹ đạo, vẫn giữ PWM.
- CAD OFF hủy tự bật cho những lần sau, không tắt PWM hiện tại. D ngắt PWM và tay có thể rơi. Cần đỡ cơ cấu trước khi dùng.
- Đổi tâm, chiều hoặc hiệu chuẩn rồi lưu sẽ cần xác nhận lại CAD SAVE. Khi mất cấu hình, phải căn lại. Không lấy q=0 trên màn hình làm bằng chứng góc thực.
