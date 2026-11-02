# CV03 — Báo cáo kiểm tra và code-review

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

Ngày 14/10/2026. Nguồn: đặc tả 1.2, CV03; baseline CV02 b0d2091, commit triển khai được review 626ce44. Không đăng/push GitHub.

## Build ESP32

PlatformIO build thành công: esp32-s3-devkitc-1, espressif32 6.12.0, framework Arduino 3.20017.241212+sha.dcc1105b, GNU C++17. RAM 20,272/327,680 byte (6.2%), flash 292,529/3,342,336 byte (8.8%). Chưa nạp/test CV03 trên board trong phiên triển khai này.

## TDD và kiểm tra hành vi

Tám nhóm host test đều đạt, biên dịch g++ C++17 với -Wall -Wextra -Werror -pedantic: safety, runtime, ranges, sonar, logger, capture, boot, startup_runtime. Giữ sáu nhóm hồi quy CV01/CV02 và thêm boot/controller cùng toàn bộ main ở ranh giới GPIO/ngắt/time/Serial.

Đã quan sát lỗi đỏ trước sửa: tiến trước hết 5 giây; IR chưa ngắt/giữ; lỗi siêu âm sớm làm hết cửa sổ trước 5 giây; đang tiến ở 30cm bị dùng nhầm ngưỡng bắt đầu 35cm; phục hồi diễn ra giữa các lượt gọi controller có thể dùng nhầm ngưỡng tiếp tục. Sau sửa các test đều đạt.

| Test | Kết quả trên máy | Phần cứng còn chờ |
|---|---|---|
| T01 | Dừng trước 5 giây, tiến sau mốc khi dữ liệu mới/đủ và trước ≥35, hai bên >15 | Thời gian thực, chiều hai bánh và chuyển động |
| T02 | IR trong giai đoạn khởi động/đang tiến giữ lỗi ngay | Thử IR trên giá kê |
| T27/T28 | Lượt khởi tạo mới có đủ 5 giây; LOW hoặc begin lặp không xóa lỗi trong lượt cũ | RESET vật lý; GPIO trước khi firmware khởi tạo |
| T31 | Dữ liệu thiếu ở 5 giây → cửa sổ 2 giây; hết hạn giữ lỗi; đủ mẫu trong hạn → đánh giá đường rồi tiến | Cấp/khôi phục tín hiệu trên board đúng cửa sổ |
| Chặn tiến tối thiểu | 25cm dừng đang tiến; 35cm cho bắt đầu lại; 15cm bên chặn; chờ mẫu mới sau dừng; 10cm trước giữ lỗi | Quãng dừng thân robot, vật phản xạ thực tế |
| T18–T21 hồi quy | Timeout/stale/phục hồi/giữ lỗi, không tự tiếp tục yêu cầu cũ | Ngắt bánh thực tế cùng cảm biến |

T27/T28 không được test bằng cách gọi setup lặp trên cùng biến toàn cục và giả vờ đó là RESET. Test kernel dùng trạng thái/đối tượng mới để mô phỏng khởi động mới; reset điện thực cần board.

Test startup_runtime gọi main thật với GPIO/IRQ giả lập và phản hồi HC-SR04 theo thời gian: toàn bộ GPIO động cơ LOW trước mốc; cả hai bánh có lệnh tiến sau 5 giây; không phát LOW/HIGH liên tục khi đang chạy; IR vẫn đưa GPIO về dừng khi Serial không có chỗ ghi. MOTOR là lệnh đầu ra, không phải phản hồi encoder.

## Standards

Review độc lập: không có phát hiện cần sửa. BootDrive giữ logic trong một module; SafetyRuntime là đường xuất GPIO bánh; observeIr không gây bật/tắt mỗi vòng; enums/thời gian unsigned/log bounded phù hợp. Reviewer chạy độc lập tám nhóm test đều đạt.

## Spec

Review độc lập: không có lỗi chặn. RangeBank(true) giám sát trong 5 giây mà không hết hạn phục hồi sớm; sau mốc mới bắt đầu cửa sổ nếu cần. IR và RESET đúng chính sách. Ngưỡng bắt đầu/tiếp tục, đánh giá sau phục hồi và mẫu mới sau dừng đúng nguồn yêu cầu. Chặn tiến tối thiểu theo quy tắc đã duyệt được ghi là một phần của CV04, không nhận là hoàn thành CV04/CV05. Reviewer chạy độc lập tám nhóm đều đạt.

Tổng phát hiện còn mở: Standards=0, Spec=0.

## Phạm vi nghiệm thu

CV03 có chuyển động thật và chưa được nghiệm thu phần cứng. Kê bánh, giữ bề mặt dưới IR; chuẩn bị ngắt nguồn động cơ để dừng lâu vì RESET sẽ xét tự chạy lại sau 5 giây. Không có quay tránh/lùi. Chưa chứng minh quãng dừng hoặc GPIO trong khoảng reset vật lý bằng host test.

Log người dùng trước triển khai CV03 đã thể hiện CV02 READY, lỗi→phục hồi và FAULT_HELD sau đúng 2 giây vẫn giữ khi mẫu VALID trở lại; IR giữ ưu tiên. Chưa tự suy diễn mọi tình huống được lặp đủ 3 lần. CV01 có xác nhận riêng qua test IR đứng yên.

Bước tiếp theo: test CV03 theo README, mỗi tình huống ít nhất 3 lần. Nếu sai, diagnosing-bugs. Nếu đạt, implement + tdd cho CV04 rồi code-review; CV05 sau đó mới quay tìm hướng.
