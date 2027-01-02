> **Tài liệu cũ.** Dùng [Huong_dan_Auto.md](Huong_dan_Auto.md) cho quy trình hiện tại.

# Robot 5 servo • Phân loại bằng webcam cố định

Đã cập nhật RobotArm_4DOF và tạo Vision bên trong dự án. Firmware giữ bảng DH, kênh M1–M5 và USB CDC. Dùng sorter.py cho quy trình mới. Các lệnh V, CP, CH cũ không đi qua bộ lọc, RANSAC và xác nhận của sorter.py. Không chạy đồng thời hai chương trình trên cùng cổng.

## 1. Xem ảnh trước khi kết nối robot

Trong PowerShell, vào thư mục Vision. Môi trường .venv đã cài sẵn trên máy này. Khi chuyển sang máy khác cần tạo lại bằng python -m venv .venv rồi chạy .\.venv\Scripts\python.exe -m pip install -r requirements.txt.

~~~powershell
Set-Location "C:\Users\ADMIN\STM32CubeIDE\workspace_1.18.0\RobotArm_4DOF\Vision"
.\.venv\Scripts\python.exe sorter.py --camera 0
~~~

Không có --port thì chương trình chỉ xem ảnh và không mở cổng COM. Cửa sổ cần hiển thị đúng 1280 × 720. Chọn lại chỉ số nếu cần. Phím Q hoặc Esc thoát. Camera phải thấy cả vùng gắp và ô đích khi robot ở Home. Giữ cố định vị trí, tiêu cự và độ phân giải. Mô hình này giả định vật đứng yên và các tâm nhìn thấy nằm trên cùng một mặt phẳng. Không dùng cho nhiều cao độ, băng tải đang chạy hay camera gắn trên tay.

## Nhận diện hình dạng và kích thước

Đã tích hợp phần xử lý từ camera_detect_color_shape_xyz.py và chức năng tìm camera của findcam.py. Chỉ chạy sorter.py. Không mở đồng thời hai ứng dụng trên cùng camera.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --scan
.\.venv\Scripts\python.exe sorter.py --camera 0 --masks --log
~~~

Không dùng --port trong lúc kiểm tra hình ảnh. --masks mở mặt nạ từng màu, --log in dữ liệu JSON khoảng một giây một lần. Không có camera.npz thì chỉ hiển thị pixel. Hiệu chuẩn tại mặt trên của vật, cùng độ cao cho mọi vật và ô đích. Đường bao được khử méo, đổi sang hệ đế bằng H rồi mới tính trọng tâm, chiều dài, chiều rộng, diện tích và đường kính tương đương.

Màu quyết định ô đặt. TRIANGLE, SQUARE, RECTANGLE, CIRCLE và UNKNOWN là nhãn quan sát. Hình lạ vẫn được nhận diện theo màu. Không suy ra góc xoay cổ tay từ góc ảnh. Zcfg là object_top đã cấu hình, không đo bằng webcam. Lệnh O vẫn dùng pick_z cho tâm kẹp và góc kẹp theo màu. Không dùng tỉ lệ mm/pixel ví dụ trong mã camera cũ.

Trước khi lập lệnh, phải có 7 khung ổn định liên tiếp. EDGE báo vật bị cắt hoặc quá sát biên vùng hiệu chuẩn. TOO WIDE báo bề rộng tối thiểu ở vùng gắp từ 20,4 mm trở lên. CHECK RADIUS báo đường bao vượt bán kính vật dùng cho hộp tránh va chạm. TOO SMALL báo đường kính bao 2 lần bán kính đo từ trọng tâm không vượt khe kẹp sau đóng. Bốn trạng thái này làm mất hiệu lực cả khung khi lập kế hoạch. OUTSIDE nằm ngoài vùng hiệu chuẩn nên không tham gia lập kế hoạch. Các nhãn kích thước không đảm bảo kẹp vừa ở góc thực tế. Kiểm tra vật mẫu, khoảng hở và cấu hình trước khi cho phép chuyển động. Giữ vật ngoài vùng quan sát cách xa quỹ đạo.

Với góc đóng g tính bằng độ, khe lý tưởng là 20,4 − 12πg/180 mm. Ở 16° khe còn khoảng 17,05 mm. Kiểm tra này chỉ loại trường hợp chắc chắn quá nhỏ theo đường bao đo được. Nó không suy ra lực kẹp, chiều dày hoặc bề rộng theo hướng má kẹp. Không tự tăng góc đóng. Mỗi vật trong cảnh phải có đúng một đối ứng riêng cùng màu qua các khung và trước khi phát lệnh.

Giữ ngưỡng min_area của trạm, đơn vị pixel vuông. Hạ ngưỡng nếu vật nhỏ bị bỏ sót sau khi kiểm tra nhiễu ở cả nguồn và đích. Khi đổi object_radius cần đo lại vùng chiếm chỗ của mọi vật và kiểm tra khoảng cách giữa các ô. Không tăng tham số chỉ để bỏ cảnh báo.

Chạy kiểm thử ngoại tuyến bằng python test_shapes.py, python test_sorter.py và python test_calibration.py trong môi trường đã cài requirements.txt.

## 2. Hiệu chuẩn

1. Dùng phím C lưu ít nhất 10 ảnh khác nhau vào boards. Bàn cờ ví dụ có 9 × 6 góc trong, cạnh ô 20 mm. Nghiêng bảng theo nhiều hướng, phủ giữa và bốn góc ảnh. Không trộn ảnh của các camera khác nhau. Dùng thư mục ảnh mới nếu thay thiết lập.
2. Đặt các mốc tại độ cao quan sát mặt vật. Phím P lưu ảnh gốc plane.png. Đo XY bằng mm từ chân trục đế, X hướng trước, Y bên trái. Đo tối thiểu 9 mốc trải rộng bao quanh vùng gắp và cả ô đích, thêm ít nhất 3 mốc độc lập. Tạo marks.csv với dòng đầu x_mm,y_mm,holdout. Mỗi dòng ghi X,Y và 0 để khớp hoặc 1 để kiểm tra độc lập. Không dùng tọa độ ví dụ như số đo thật.
3. Chạy lần lượt hai lệnh sau, đổi grid, square và camera nếu khác. Bấm các mốc theo thứ tự hiện trên ảnh. U hoàn tác, Enter lưu points.csv.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --mark marks.csv
.\.venv\Scripts\python.exe sorter.py --camera 0 --calibrate boards --grid 9 6 --square 20
~~~

Bộ giải lưu camera.npz sau khi RMS nội tại ≤1 pixel, RANSAC ngưỡng 2 mm giữ ít nhất 8 và 75% điểm khớp, sai số lớn nhất trên mốc độc lập ≤3 mm. Không đạt thì kiểm tra lại ảnh, tâm mốc và đơn vị. Nếu đã có kết quả cũ, lần hiệu chuẩn thất bại không ghi đè nó. Không dùng lại kết quả cũ sau khi thay camera hoặc chuyển gá. Kiểm tra lại trên vật thật trong chế độ xem trước. Sai số cho phép còn phụ thuộc khe kẹp và kích thước vật.

## 3. Cấu hình bàn làm việc

Mở station.json. Mặc định commissioned=false khóa điều khiển từ chương trình webcam. Toàn bộ giá trị bố trí là ví dụ.

- pick_rect = [xmin,ymin,xmax,ymax] và pick_z là độ cao TCP gắp. Mỗi màu có danh sách bins gồm các ô [x,y,z] riêng biệt. Các góc vùng gắp và tâm ô phải nằm sâu ít nhất 5 mm trong vùng hiệu chuẩn. Không xếp chồng vật. Cần nhận diện được vật tại đích.
- grip là góc đóng từng màu, lớn hơn 0 và tối đa 56 độ. Khe danh nghĩa bằng 20,4 − 12πg/180 mm. Kiểm tra lại với vật thật. object_radius và object_top mô tả bán kính bao và độ cao đỉnh vật so với mặt bàn. clearance là khoảng cách loại ô đã có vật, tối thiểu 35 mm.
- boxes chứa các hộp cấm [xmin,ymin,zmin,xmax,ymax,zmax] của thành khay, cột và đồ gá. Tách từng vách, không bao cả khoảng rỗng cần gắp. Tối đa 16 hộp gồm vật khác camera nhận được. Hộp động chỉ được gửi trước lúc lập kế hoạch. Hệ thống không phát hiện người hoặc vật mới đi vào giữa chu kỳ.
- min_area tính theo pixel vuông. Sửa HSV trong sorter.py nếu sai màu. Bộ lọc cần 7 khung liên tiếp, ghép cùng màu trong 5 mm, dao động tối đa 2,5 mm quanh trung vị. Điều chỉnh ngưỡng sau khi đo độ nhiễu. Tránh nền hoặc tay kẹp cùng màu vật.
- Kiểm tra chiều servo, tâm, biên PWM, góc khớp, hành trình và khoảng hở trên cơ cấu thật. Bộ giới hạn tốc độ thử nghiệm theo thứ tự M1–M5 là 65,45,50,75,65 độ/s và gia tốc 130,90,100,150,130 độ/s². Điều chỉnh vmax, amax, kích thước trong collision và giới hạn trong robot_kin.c rồi build lại nếu cần. Chỉ đặt commissioned=true khi đã kiểm tra các mục này.

## 4. Chạy có giám sát

Cần nạp đúng firmware mới trước khi dùng. Không tự bật servo từ Python. Chỉ kết nối sau khi đã hiệu chuẩn và đưa robot về Home với g=0 bằng bộ điều khiển. Đóng terminal đang giữ COM. Thay COM5 bằng cổng thực.

~~~powershell
.\.venv\Scripts\python.exe sorter.py --camera 0 --port COM5
~~~

RDY kiểm tra trạng thái lệnh Home và xung, không có cảm biến góc thực. Space thực hiện một chu kỳ, A trên cửa sổ webcam bật lặp tới khi không còn phương án. Esc hoặc Q yêu cầu dừng qua USB khi đang chuyển động. S chỉ dừng nội suy và giữ lệnh vị trí. Khi mất liên lạc không thể đảm bảo dừng. Phải có phương tiện dừng phần cứng độc lập, tránh vùng quét. Không chạy U, Z hay lệnh tay trong ca tự động.

## 5. Các kiểm tra và giới hạn

- CLR xóa hộp cấm trong RAM, BOX thêm hộp. EST nhận 9 tham số giống O, kiểm tra 8 bước và đường về Home, trả COST theo giây hoặc REJECT mã lỗi và bước. Mã 12 là nguy cơ va chạm. Chọn chu kỳ khả thi có thời gian thấp nhất, tính lại sau từng vật. Đây là lựa chọn tham lam, không đảm bảo tối ưu cả lô.
- Kiểm tra 49 mẫu mỗi đoạn và kiểm tra lại mỗi lần xuất quỹ đạo. Mô hình dùng đoạn thẳng với hộp nới rộng, mặt bàn, đế và khoảng cách giữa kẹp với cánh trên. Không mô phỏng toàn bộ CAD, dây điện, độ võng hoặc hình dạng tải. Có thể bỏ sót va chạm giữa mẫu hoặc từ chối nhầm. Phải giữ vùng làm việc đã kiểm chứng.
- Quintic dùng cực trị vận tốc và gia tốc, thêm ước lượng sai phân IK cho đường thẳng. T làm thời gian sàn. F từ 1 đến 10 chỉ làm chậm. Chu kỳ danh định 20 ms. Thời gian dự báo không gồm chờ ảnh hay độ trễ servo.
- Sau DONE, chờ ảnh mới và so sánh nguồn, đích, các vật còn lại. Thành công khi vật biến mất ở nguồn, xuất hiện đúng màu trong 10 mm ở ô trống đã chọn và các vật khác giữ nguyên. Chỉ thử lại nếu cảnh cũ còn nguyên, trong giới hạn retries từ 0 đến 2, mặc định 1. Nếu không chắc chắn thì dừng. Đây là xác nhận bằng hình ảnh sau thả, chưa có cảm biến lực hoặc xác nhận đang giữ vật giữa đường.
- Kiểm thử PC gồm ảnh tổng hợp, giả lập phần cứng và bộ xử lý lệnh C. Xem Tests. Chạy test_calibration.py và test_sorter.py bằng Python của Vision. Để tích hợp, biên dịch Tests/test.c trên PC với đường dẫn include Core/Inc và Core/Src, truyền đường dẫn exe làm đối số cho test_sorter.py. Không đưa test.c vào firmware.

