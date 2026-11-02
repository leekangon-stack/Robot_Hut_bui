# Kiểm tra tránh vật cản và lùi — 31/10/2026

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

## Phạm vi đã thay đổi

- `include/safety_interlock.hpp`: bổ sung lệnh Reverse, trạng thái Reversing, lỗi ReverseLimit.
- `include/boot_drive.hpp`, `src/boot_drive.cpp`: dừng ổn định, chờ đo mới, lùi khi C≤18 cm hoặc không đủ bên quay; dừng sớm khi mẫu giữa mới ≥25 cm; giới hạn hai đoạn lùi, tính cả đoạn bị ngắt. Phát STOP từ 198 ms cho mục tiêu 200 ms; giữ cơ chế quay tìm đường tối đa 1 giây đang có.
- `src/safety_runtime.cpp`: lùi bằng IN2/IN4 HIGH, vẫn qua khóa IR và ngõ dừng chung.
- `src/status_logger.cpp`: hiển thị REVERSING/REVERSE/REVERSE_LIMIT.
- Cập nhật README, đánh dấu đặc tả cũ khi mâu thuẫn; lưu nghiên cứu có nguồn trong `research_obstacle_avoidance.md`.
- Thêm kiểm tra lùi, cập nhật tình huống tích hợp và chế độ tắt lùi. Bộ chạy test tạo tệp tạm trong dự án và dùng đuôi .exe để chạy trên Windows.

## Kết quả trên máy

`python tests/run_tests.py`: **PASS**, 11 nhóm và 4 kịch bản bổ sung của nhóm startup_runtime, tổng 15 lượt chạy chương trình kiểm tra. Biên dịch với C++17 và `-Wall -Wextra -Werror -pedantic`.

Đã kiểm tra:

- Ngưỡng lùi tại 18 cm, dừng lùi tại 25 cm; trường hợp 2/9,9/10 cm, trên ngưỡng và khoảng trễ chống dao động.
- Dừng đủ 200 ms trước lùi; mẫu kích trước mốc ổn định không được dùng để khởi động lại. Vật tiến gần trong lúc đang đánh giá cũng phải qua dừng ổn định.
- Phát STOP chính xác tại mốc phần mềm 198 ms; thử tràn `micros()`. Tích hợp main/IRQ/GPIO bước khoảng 1 ms xác nhận thời gian phát lệnh lùi không vượt 200 ms, kể cả Serial hết chỗ ghi.
- Mẫu giữa kích trước khi lùi không được kết thúc đoạn lùi như mẫu mới.
- Lùi → dừng/đo mới → quay → dừng/đo mới → tiến; không bên nào đủ quay thì thử lùi có giới hạn.
- Cấm đoạn lùi thứ ba, giữ lỗi sau khi vật đã ra xa. Bộ đếm chỉ xóa sau 2 giây tiến liên tục.
- IR ngắt khi chuẩn bị lùi/đang lùi và giữ lỗi. Mất echo/dữ liệu cũ dừng lùi, không nối tiếp phần lùi sau phục hồi; đoạn ngắt vẫn bị tính.
- Đúng chân lùi cả hai bánh và nhãn log; các kiểm tra khởi động, sonar, tránh, ưu tiên lỗi và tùy chọn tắt lùi vẫn đạt.

`platformio run`: **SUCCESS**, ESP32-S3-DevKitC-1, Espressif32 6.12.0, Arduino.

- RAM: 21.368 / 327.680 byte (6,5%).
- Flash: 293.981 / 3.342.336 byte (8,8%).
- Firmware: `.pio/build/esp32-s3-devkitc-1/firmware.bin`.

## Chưa kiểm chứng trên robot thật

Chưa nạp hoặc vận hành phần cứng trong lần sửa này. Test chứng minh quyết định và GPIO mô phỏng, không chứng minh phanh cơ khí, góc quay, quãng lùi hoặc độ trễ vòng lặp thực tế. Cần thực hiện các bài kê bánh/sàn phẳng trong README; ngưỡng mới là tham số ban đầu để hiệu chỉnh.

Ba sonar và IR hiện tại không quan sát đầy đủ phía sau. Hai đoạn lùi ngắn vẫn có thể chạm vật hoặc lùi khỏi mép sàn phía sau. Ưu tiên bổ sung cảm biến khoảng cách và chống rơi phía sau trước khi chạy tự chủ trong môi trường không kiểm soát.
