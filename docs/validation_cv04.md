# CV04 — Kiểm tra triển khai ngày 15/10/2026

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

## Phạm vi và ranh giới

Đặc tả1.2, ticket CV04: T04/T05/T26/T29. Giữ ranh giới hành vi đã chốt từ CV02/CV03: cảm biến có thời gian + thời gian/RESET → motion/state/reason và GPIO đầu ra. Các lớp nội bộ thật được ghép; chỉ giả lập thời gian/GPIO/IRQ/Serial ở biên phần cứng. Không thêm seam chưa duyệt.

Ngưỡng điều khiển kế thừa CV03 đã đáp ứng yêu cầu qua các ca bổ sung; không thay đổi để tạo diff. Chỉ bổ sung observability cho EVENT trạng thái: giữ khoảng cách L/C/R và IR tại thời điểm ghi nhận, không lấy số đo lúc truyền muộn. Bộ đệm hữu hạn8 sự kiện, xuất tối đa32 byte/lượt khi Serial có chỗ; snapshot500ms và sonar65ms giữ nguyên. Không phải ghi log ngoại tuyến.

## TDD và kiểm tra

- RED: test_logger thất bại với thông báo "CV04: event keeps decision-time distances even when serial drains later" trên logger CV03.
- GREEN: bổ sung snapshot vào event; test đạt, kể cả Serial bị chặn trong lúc số đo thay đổi.
- Hành vi khoảng cách đã tồn tại: các ca mới là kiểm tra hồi quy/đặc tả, không tuyên bố chúng từng đỏ trên CV03.
- test_obstacles: cả hai phía ranh giới10/25/35/15cm; một mẫu gần dừng ngay; hai bên dưới10cm không bị gán lỗi phía trước; dao động25cm không tự tiến dưới35cm; IR ưu tiên khi đã giữ lỗi vật cản.
- test_startup_runtime: xung ECHO qua sonar/IRQ/main/điều khiển/GPIO thật của ứng dụng, mô phỏng phần cứng. C20cm dừng; C30cm giữ dừng; C35cm tiến; trái/phải 15cm dừng; C10cm giữ lỗi dù trở lại 100cm; Serial nghẽn không làm bỏ qua dừng. Kiểm tra IR đang chạy với Serial nghẽn vẫn có trong test_runtime kế thừa.
- 9 nhóm host tests đều qua với C++17, -Wall -Wextra -Werror -pedantic.
- Kiểm tra độ nhạy: bốn biến thể tạm thay25→24,35→34,15→14,10→9 đều bị test_obstacles phát hiện; không lưu các biến thể vào source phát hành.

## Build ESP32-S3

PlatformIO build thành công, exit0: espressif32@6.12.0, Arduino framework3.20017.241212+sha.dcc1105b, board esp32-s3-devkitc-1. RAM21,264/327,680byte (6.5%); flash292,757/3,342,336byte (8.8%). Firmware tạo thành công.

Môi trường mới cài lại toolchain; mirror đầu trả tệp sai checksum, PlatformIO chuyển mirror, không bỏ kiểm tra checksum. Lần đầu chờ kết quả bị duyệt tự động chặn vì đích telemetry collector.platformio.org. Đã đọc source PlatformIO xác nhận cấu hình hỗ trợ PLATFORMIO_SETTING_ENABLE_TELEMETRY=no; chạy lại với telemetry tắt, thành công. Không yêu cầu quyền gửi telemetry, không thay code công cụ để né kiểm tra.


## Review

Mốc so sánh: 116c55043969dec7456aefce7e3439bd46bce6d2 (CV03 trước CV04). Dùng git diff 116c55043969dec7456aefce7e3439bd46bce6d2...HEAD. Hai reviewer độc lập đã kiểm tra diff từ mốc này đến 296100d, tự chạy lại 9 nhóm test và không chỉnh source.

## Standards

Không có finding. Logger giữ hàng đợi hữu hạn và mỗi lần ghi tối đa32 byte theo availableForWrite; formatRanges dùng chung cho EVENT và snapshot. Test qua public interface và biên phần cứng, không truy cập nội bộ. Các thay đổi không thêm abstraction điều khiển hoặc sửa ngưỡng tùy ý.

## Spec

Không có finding cần sửa trong phạm vi CV04. T04/T05/T26/T29 đáp ứng ranh giới, mẫu gần đầu tiên, hysteresis và giữ lỗi. EVENT có dữ liệu tại lúc enqueue phù hợp yêu cầu quan sát M5, không thêm quay/lùi/PWM. Nghiệm thu phần cứng vẫn chờ, không tuyên bố từ host tests.

Tổng: Standards 0 finding; Spec 0 finding. Quãng dừng thật và hiện tượng đôi lúc không tiến lại trên sàn chưa được chứng minh/sửa trong phiên này.

## Phần cứng và vấn đề mở

Người dùng báo4 bài trên sàn CV03 đạt, dừng cách mặt cảm biến khoảng 25cm; xác nhận bánh thật giữ lỗi khi C≤10cm dù đưa vật ra xa. Không suy diễn toàn bộ T01–T31 hoặc3 lần/bài đã nghiệm thu.

Đôi lúc không tiến lại trên sàn dù người dùng thấy trống; kê bánh đúng. Chưa có log tại hiện tượng. Không tuyên bố đã xác định nguyên nhân hoặc sửa lỗi này. Có đoạn log CV03 phát FORWARD66ms rồi STOP; thiếu số đo ngay sự kiện. EVENT mới hỗ trợ điều tra lần tái hiện, không bảo đảm loại bỏ hiện tượng. CV04 chưa nạp/test phần cứng trong phiên này.

CV05 chưa triển khai quay, thời gian ổn định200ms hay lựa chọn hướng. Chưa tăng ngưỡng, thêm lọc, PWM, điều khiển qua Serial hoặc giới hạn30 giây. Không đăng GitHub.
