# CV04 — Hiệu chỉnh STOP 30 cm, 15/10/2026

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

## Yêu cầu và phạm vi

Người dùng duyệt STOP phía trước≤30cm thay25cm; tiến lại≥35cm, hai bên>15cm, giữ lỗi≤10cm và IR giữ nguyên. Đặc tả cập nhật1.3. Mục tiêu phần cứng khi đứng hẳn cách vật≥15cm tính từ mặt cảm biến giữa, không chạm thân; chưa bảo đảm bằng đổi hằng số.

Thân40×30cm; A=27 B=13 S=27cm; cảm biến bên45°. Quay thủ công đã xác nhận không chạm. C ổn định theo người dùng khi đo tĩnh20/43/118cm và motor quay kê bánh. IR=1 trong các lần trước là thao tác di chuyển robot, không kết luận lỗi IR. Chưa xác định chính xác quãng trượt; dữ liệu STOP/siêu âm/thước không thay thế đo chuyển động có đồng bộ.

## TDD và kiểm tra

Ranh giới đã chốt: sensor/time → motion/state/reason, xung ECHO/GPIO/Serial ở biên phần cứng. Không thêm seam hoặc test private.

- RED: test_obstacles mới với29.9/30.0/30.1cm thất bại trên code25cm: FAIL T04 running front boundary30, one new near sample stops immediately.
- GREEN: chỉ đổi kFrontStopCm=30.0f; test qua.
- Ranh giới25/29.9/30/30.1/34.9/35cm; deadband30–35cm;32cm tiếp tục nếu đang tiến và không tiến nếu đã dừng. T26 lỗi10cm, hai bên15cm và IR ưu tiên vẫn qua.
- Test_boot cập nhật30cm dừng,32cm tiếp tục; test_startup_runtime dùng xung1740µs=30cm ngắt cả hai motor,1856µs=32cm giữ dừng,2030µs=35cm tiến lại kể cả Serial nghẽn.
- 9 nhóm host tests đều PASS, C++17 -Wall -Wextra -Werror -pedantic. Các test hiện hành dùng hợp đồng1.3, các báo cáo cũ25cm là lịch sử.

## Build

PlatformIO espressif32@6.12.0, Arduino3.20017.241212+sha.dcc1105b, esp32-s3-devkitc-1: SUCCESS. Telemetry tắt bằng cấu hình chính thức. RAM21,264/327,680byte; flash292,757/3,342,336byte. Chưa nạp/test robot thật trong phiên này.

## Review

So sánh từ63201318f4678c013f645b01d80146ff3019569a (CV04 trước hiệu chỉnh). Hai reviewer độc lập kiểm tra diff đếnab54b69, tự chạy9nhóm test.

## Standards

Không có finding cần sửa. Thay đổi production chỉ một hằng số có tên; giữ ranh giới sensor/time và motor; test hành vi quan sát/GPIO, không thêm abstraction hoặc smell mới. Tài liệu25cm đã đánh dấu lịch sử.

## Spec

Không có finding. STOP≤30cm, restart≥35cm, bên>15cm, giữ lỗi≤10cm/IR và timing đúng yêu cầu. Không thêm quay/PWM/filter. Mục tiêu đứng hẳn≥15cm vẫn chờ ít nhất3lượt phần cứng.

Tổng: Standards0finding; Spec0finding; hardware pending.

## Nghiệm thu cần làm

Kê bánh kiểm tra30/32/35cm, bên15cm, IR/lỗi10cm/RESET giữ nguyên. Sau đó vật cố định, cùng sàn/nguồn/tải/xuất phát, ít nhất3lượt; thước từ cảm biến lúc đứng hẳn phải≥15cm mọi lượt và thân không chạm vật. Nếu có lượt<15cm thì chưa đạt, không tăng ngưỡng thêm theo phỏng đoán. Vẫn chưa có quay tự động CV05, PWM, bộ lọc hoặc thay đổi lịch đo/log. Không đăng GitHub.
