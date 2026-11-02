# Robot ESP32-S3 — autonomy-v4

Cập nhật 03/11/2026. Firmware vận hành tự động: **bật nguồn → kiểm tra 5 giây → tiến → gặp vật thì dừng/lùi/quay → tiếp tục đi**. Không cần lệnh Serial hoặc RESET sau mỗi lần tránh vật. Đã build lại firmware sau sửa luồng quay; chưa nạp firmware trong phiên này.

## Hoạt động

| Tình huống | Xử lý |
|---|---|
| Đường trống sau khởi động | Tự tiến khi giữa ≥35 cm, hai bên >15 cm, IR bình thường và sonar đủ dữ liệu |
| Đang tiến, giữa ≤30 cm | Dừng, đo mới; nếu vẫn chặn thì dừng ổn định và lùi ngắn trước khi quay |
| Lùi tạo khoảng quay | Tối đa mục tiêu 200 ms; bảo vệ tại 195 ms, điều hướng phát STOP tại 198 ms; mẫu giữa mới ≥35 cm có thể kết thúc sớm |
| Sau lùi | Dừng ít nhất 200 ms, lấy bộ đo mới; bắt buộc chọn bên ≥30 cm để quay khi trước >18 cm, kể cả trước đã ≥35 cm; chưa được tiến thẳng |
| Vẫn quá sát phía trước ≤18 cm | Có thể dùng đoạn lùi thứ hai; không cố quay vào vật quá gần |
| Quay | Hai bánh đối chiều, thời gian tối thiểu bình thường 800 ms, giới hạn 1 giây; bảo vệ tại 995 ms; sau 800 ms, hai mẫu giữa mới liên tiếp ≥35 cm cho kết thúc quay sớm; nguy hiểm vẫn ngắt ngay |
| Sau quay | Dừng ít nhất 200 ms, đo mới rồi tiến hoặc tiếp tục tránh |
| Hai lần quay chưa tìm được đường | Có thể lùi bổ sung nếu còn ngân sách; khi có hai hướng đủ chỗ, đổi hướng sau hơn hai lần thử kể từ lần lùi gần nhất |
| Một bên ≤15 cm | Ngắt mọi chuyển động; giữ SIDE_BLOCKED đến khi cả hai bên >18 cm, đủ ổn định và mẫu mới |
| Hết ngân sách tránh | WAIT_FOR_PATH: đứng chờ, đánh giá lại mỗi 3 giây bằng mẫu mới; tự xét quay còn dang dở hoặc tiến khi đã hoàn thành quay và đường đủ trống |
| Sonar lỗi | Dừng, phục hồi 2 giây; nếu thất bại thì chờ 1 giây rồi tự mở lại cửa sổ xác nhận mới |
| IR báo mất sàn hoặc CONTROL_TIMEOUT | Dừng giữ lỗi; xử lý nguyên nhân rồi RESET. Không tự xóa hai lỗi bảo vệ này |

Tối đa 2 đoạn lùi và 8 đoạn quay thông thường trong một lần tránh; quay bị sonar ngắt có ngân sách riêng 8. Đoạn lùi bị ngắt vẫn tính. Chờ hoặc lỗi sonar không xóa ngân sách: không lùi lặp vô hạn trong vùng sau chưa quan sát. Chỉ sau 2 giây tiến liên tục mới bắt đầu ngân sách mới.

“Vận hành liên tục” nghĩa là chương trình luôn theo dõi và tự quyết định; không phải bánh phải quay khi đang bị vây kín hoặc cảm biến lỗi. Robot hiện đi theo phản ứng tránh vật cản, chưa có bản đồ, vị trí đích, encoder, góc quay đo được hay bảo đảm phủ sạch phòng.

## Nạp và sử dụng

Mở thư mục có `platformio.ini`, dùng PlatformIO **Upload**, sau đó cấp nguồn cho robot. Chương trình tự hoạt động sau khoảng khởi động 5 giây khi đủ điều kiện. Không cần mở máy tính/Serial để robot chạy. Kê bánh khi nạp vì chương trình tự chạy khi khởi động; RESET không phải nút giữ dừng.

Mở Monitor 115200 khi cần xem trạng thái. Dòng `FW=autonomy-v4` giúp xác nhận đã nạp đúng bản. Các trạng thái chính: RUNNING, REVERSING, TURN_LEFT/RIGHT, SETTLING, SIDE_BLOCKED, RECOVERING, WAIT_FOR_PATH. `AUTO_RETRY`/`AUTO_RECHECK` không yêu cầu RESET. MOTOR là lệnh GPIO, không phải phản hồi đo bánh.

## Phần cứng

| Thiết bị | Chân |
|---|---|
| L298N IN1–4 | GPIO4/5/6/7; OUT1/2 trái, OUT3/4 phải |
| HC-SR04 trái | TRIG10, ECHO8 qua chia áp |
| HC-SR04 giữa | TRIG11, ECHO13 qua chia áp |
| HC-SR04 phải | TRIG12, ECHO15 qua chia áp |
| IR | OUT16 INPUT_PULLUP, VCC3V3, GND chung |

HC-SR04 VCC5V; ECHO qua 10kΩ tới GPIO, điểm GPIO qua 20kΩ xuống GND. Nếu dây ECHO trái thực tế ở GPIO14, chỉnh `src/sonar_runtime.cpp` khớp dây. Giữ cấu hình nguồn/jumper ENA/ENB đã dùng; bản này không đổi chân nối hoặc bổ sung PWM.

Tiến: IN1/3 HIGH; lùi: IN2/4 HIGH; trái: IN2/3 HIGH; phải: IN1/4 HIGH; STOP: cả bốn LOW. Không đảo thuật toán để che motor đấu ngược.

Robot chưa quan sát phía sau hoặc có chống rơi phía sau. Phạm vi sử dụng phù hợp hiện tại là sàn phẳng, vùng sau đủ trống, có giám sát. Không có căn cứ khẳng định phần mềm đã loại bỏ mọi nguyên nhân robot quay nhích hoặc thiếu lực.

## Tài liệu và xác minh phần mềm

- [Thiết kế, nghiên cứu và lựa chọn triển khai](docs/autonomy_design.md).
- [Đặc tả hiện hành](docs/spec.md), [tiến độ](docs/project_status.md), [rủi ro](docs/risk_review.md).
- [Kết quả build và kiểm thử hiện hành](docs/validation_current.md): 30 lượt đạt, gồm 13 nhóm và 17 kịch bản bổ sung. Kiểm thử chạy trên máy, không bắt người vận hành RESET từng bài.
- [Hồ sơ CV cũ](docs/cv_history.md): chỉ lưu lịch sử, không ghi đè hành vi autonomy-v4.

Lệnh dành cho phát triển: `python tests/run_tests.py`, `platformio run`. Tham số điều hướng ở `include/boot_drive.hpp`; dùng `BootDrive(ranges, false)` chỉ khi cần tắt lùi (cấu hình mặc định bật lùi).

## Sửa chống tiến–lùi tại chỗ

Từ autonomy-v3, bắt đầu lùi sẽ ghi nhớ bước quay bắt buộc. Khoảng cách tăng sau lùi không xóa bước này; lỗi sonar hoặc sát bên ngắt quay cũng không xóa. Chỉ khi một đoạn quay hoàn tất bình thường mới cho xét tiến. Nếu phía trước đã trống nhưng không có bên nào ≥30 cm để quay, robot chờ, không tiến thẳng hoặc lùi tiếp chỉ để cố quay. Dừng 200 ms và đo mới giữa lùi/quay vẫn được giữ.

## Hiệu chỉnh quay ngày03/11/2026

Bản v4 tăng mức quay tối thiểu400→800ms, chưa dùng MPU6050. Hai bánh được điều khiển ngược chiều: trái IN1..4=0/1/1/0, phải=1/0/0/1. Lệnh được giữ liên tục, không tạo PWM hoặc ngắt chân ở mỗi vòng lặp. Thời gian dài hơn không tăng điện áp/mô-men và chưa xác nhận góc90°. Nếu vẫn chỉ nhích, đối chiếu NAV/MOTOR/STOP: dừng trước800ms có thể do sonar/IR/sát bên/watchdog; nếu lệnh quay được giữ mà bánh không quay tương ứng thì cần kiểm tra dây motor, ENA/ENB, nguồn và tải cơ khí.
