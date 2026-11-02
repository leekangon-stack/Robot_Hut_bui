# Kết quả sửa bảo vệ sát bên — 31/10/2026

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

## Hành vi đã sửa

Áp dụng chung cho tiến, lùi, quay trái và quay phải: khi mẫu hợp lệ bên trái hoặc phải ≤15 cm, phát STOP ngay trong lượt xử lý mẫu. Không chỉ kiểm tra bên đang quay. Dừng ổn định ít nhất 200 ms và giữ khóa bên cho tới khi cả hai bên >18 cm, có đủ ba mẫu kích sau mốc ổn định; sau đó đánh giá đường mới.

Khi khóa bên đang giữ, vật phía trước gần không được khởi động thêm đoạn lùi; bên đối diện đủ trống không được khởi động quay. Phục hồi sonar không xóa khóa bên, chờ lâu không xóa bộ đếm tránh. IR và lỗi giữ dừng vẫn ưu tiên. Quay/lùi bị khóa bên ngắt vẫn bị tính vào ngân sách cũ. `SIDE_BLOCKED` tự nhả khi đủ điều kiện, không cần RESET.

Các tệp điều khiển thay đổi: `include/boot_drive.hpp`, `src/boot_drive.cpp`, `include/safety_interlock.hpp`, `src/status_logger.cpp`. Không đổi dây, chân motor, thuật toán thu sonar hoặc mặc định cho phép lùi đã được yêu cầu.

## Tái hiện trước khi sửa

Thêm `tests/test_side_guard.cpp` và chạy `python tests/run_tests.py` trên source cũ trước khi sửa. Nhóm mới thất bại, xác nhận quay trái không ngắt khi bên phải 3/15 cm, quay phải không ngắt khi bên trái 3/15 cm, lùi không ngắt khi một bên 3/15 cm. Đồng thời phát hiện lệnh mới có thể được phát khi vẫn sát bên. Các mẫu dùng trong test đều hợp lệ, không dựa vào lỗi hoặc dữ liệu cũ để ép dừng.

Nguyên nhân: nhánh quay chỉ xét bên đang quay; nhánh lùi chỉ xét thời hạn và khoảng hở phía trước. Chỉ thêm STOP cho hai nhánh là chưa đủ vì nhánh đánh giá có thể chọn chuyển động lại. Bản sửa dùng khóa bên chung có ngưỡng nhả riêng và yêu cầu bộ đo mới để chặn cả hai đường.

## Kiểm tra sau sửa

`python tests/run_tests.py`: **PASS**, 12 nhóm và 9 kịch bản bổ sung của nhóm startup_runtime, tổng 21 lượt chạy. C++17, `-Wall -Wextra -Werror -pedantic`.

Nhóm mới kiểm tra:

- Cả 4 chuyển động × 2 bên × các khoảng cách 3 và 15 cm: STOP ngay.
- Giữ vật sát bên trong hơn 2 giây: không phát thêm quay/lùi, không xóa ngân sách tránh.
- Khoảng 15,1/17,9/18 cm vẫn giữ; 18,1 cm cùng bộ đo đủ điều kiện cho phép đánh giá tiếp.
- Chưa hết 200 ms, mẫu trước mốc ổn định hoặc chỉ một mẫu mới: không nhả khóa.
- Mất echo, phục hồi sonar, IR và tràn `micros()` không làm mất bảo vệ.
- Chờ bị chặn hơn 35 phút với sonar tiếp tục cập nhật vẫn nhả đúng khi đủ đường. Test bổ sung ban đầu đã thất bại do so sánh timestamp với mốc quá cũ; sửa bằng cách giữ mốc kiểm tra bộ đo nhả khóa luôn mới trong thời gian bị chặn.
- Chế độ tắt tự lùi vẫn có bảo vệ bên.
- Log đọc được `NAV=SIDE_BLOCKED MOTOR=STOP STOP=SIDE_BLOCKED`.

Năm kịch bản main/IRQ/GPIO mới kiểm tra bên đối diện khi quay trái/phải, bên trái/phải khi lùi và IR khi giữ khóa bên. Kích echo qua đường thu thật của chương trình, chặn Serial, xác nhận toàn bộ motor GPIO LOW và không phát thêm chuyển động khi còn vật sát bên. Mẫu 16 cm không cho chạy lại; bộ đo rõ đường sau đó cho tiến, riêng IR đã giữ lỗi thì vẫn dừng.

Test GPIO cũ được sửa để tạo quay phải với bên phải đủ trống, thay cho dựa vào hành vi quay khi một bên 15 cm. Vẫn kiểm tra đủ hai mẫu GPIO quay trái/phải và thời gian dừng ổn định.

`platformio run`: **SUCCESS**, ESP32-S3-DevKitC-1, Espressif32 6.12.0, Arduino.

- RAM: 21.368 / 327.680 byte (6,5%).
- Flash: 294.109 / 3.342.336 byte (8,8%).
- Firmware mới: `.pio/build/esp32-s3-devkitc-1/firmware.bin`.

## Phần cần kiểm chứng tiếp

Chưa nạp hoặc chạy robot thật trong lần sửa. STOP ở đây là lệnh GPIO khi chương trình xử lý mẫu, không phải cam kết thân đứng yên ngay khi vật đi vào ngưỡng. Độ trễ lấy mẫu/phanh, vùng thân quét, ngưỡng 15/18 cm, độ ổn định sau 200 ms vẫn cần đo thật theo README.

Không có cảm biến sau nên chưa thể bảo đảm lùi tránh mọi vật/mép sàn phía sau. Chưa có mạch cắt motor độc lập khi CPU/vòng lặp kẹt; IR kẹt LOW, vùng mù sonar, dòng/nhiệt nguồn và driver vẫn là các giới hạn chưa được xóa bằng bản sửa này. [Báo cáo rủi ro có trạng thái cập nhật](risk_review.md).
