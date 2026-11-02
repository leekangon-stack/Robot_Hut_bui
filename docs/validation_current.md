# Kiểm chứng autonomy-v4 — 03/11/2026

## Mã và kết quả

Đã sửa BootDrive cho chuỗi lùi–quay, chờ đường và tự phục hồi sonar; thêm RangeBank.retryRecovery, trạng thái/log tự phục hồi và nhãn firmware. Giữ GPIO, sonar timing, IR latch, watchdog50ms và thời hạn đoạn.

`python tests/run_tests.py`: **30 lượt đạt**, gồm 13 nhóm và 17 kịch bản bổ sung. Biên dịch g++ C++17 với -Wall -Wextra -Werror -pedantic.

13 nhóm: safety, runtime, ranges, sonar, logger, capture, autonomy, avoidance, side_guard, reverse, obstacles, boot, startup_runtime.

17 kịch bản bổ sung của startup_runtime: ir_turn, ir_settle, reverse, ir_reverse, side_turn_left, side_turn_right, side_reverse_left, side_reverse_right, side_ir, stale_command, turn_hold_left, turn_hold_right, turn_flicker_left, turn_flicker_right, autonomy, backup_turn_left, backup_turn_right.

## Bằng chứng hành vi mới

- Bốn lần gặp vật liên tiếp, luân phiên trái/phải: lùi trước quay, dừng giữa các hướng, mở đường rồi tiến và tự cấp lại ngân sách sau 2 giây tiến.
- C=25 cm: lùi không tự kết thúc ngay ở ngưỡng nhả cũ; sau một đoạn lùi chuyển quay thay vì lặp lùi.
- Giữ C=10 cm trong 15 giây: chỉ hai đoạn lùi, không thêm đoạn dù nhiều lần đánh giá lại; mở đường thì quay còn thiếu rồi tự tiến, không RESET.
- Giữ C=25 cm và hai bên50 cm trong 25 giây: thử cả hai hướng, đủ tám đoạn quay và tối đa hai đoạn lùi rồi chờ; mở đường tự đi tiếp.
- Lỗi sonar kéo dài6giây: motor dừng, thử xác nhận lại; tín hiệu tốt trở lại thì tự vận hành sau đủ mẫu/ổn định. IR vẫn không tự xóa.
- Các luồng trên kiểm tra thêm mốc đồng hồ tràn. Kịch bản autonomy qua main/IRQ/GPIO xác minh chuỗi motor thực ở biên giả lập, sensor lỗi lâu rồi phục hồi, chờ đường và nhãn firmware.
- Giữ các ca chống sát bên, nhả18cm, mẫu mới sau ổn định, sonar sai/muộn, tuổi lệnh50ms, thời hạn quay/lùi, Serial nghẽn và IR ưu tiên.

Các kỳ vọng cũ về giữ lỗi vĩnh viễn khi hết lượt hoặc sonar hết hạn được cập nhật theo yêu cầu vận hành mới. Không thay các điều kiện giữ lỗi IR/CONTROL_TIMEOUT bằng tự xóa.

## Build mới

Bản v2 đã clean/build toàn bộ. Sau hiệu chỉnh v4 đã chạy `platformio run`: SUCCESS, biên dịch lại các module thay đổi và tạo firmware mới.

| Mục | Kết quả |
|---|---|
| Environment | esp32-s3-devkitc-1 |
| Platform | espressif326.12.0 |
| Framework | Arduino3.20017.241212+sha.dcc1105b |
| RAM | 21.400/327.680 byte |
| Flash | 295.601/3.342.336 byte |
| Firmware | .pio/build/esp32-s3-devkitc-1/firmware.bin |

SHA-256 firmware.bin: `5bf6ffb9791755eb6ba6211f0bf097072a1585ca765e1e2ec01b1100d5b90507`.

Chưa nạp hoặc chạy firmware mới trên robot. Host tests không đo góc, mô-men, vùng thân quét, quãng lùi, độ trễ thật hay nguồn. Các kết quả kiểm tra tạm trong báo cáo cũ không tính là đã chạy lại ở đây.

## Hồi quy tiến–lùi và quay ngắn

Trước sửa: ca phía trước10cm, bắt đầu lùi, phía trước tăng50cm thất bại với `clear front after backup must not skip the required turn`. Sau sửa, cả trái/phải và qua tràn đồng hồ đều quay trước tiến, giữ quay ít nhất800ms nếu không có nguy hiểm.

Hai kịch bản backup_turn_left/right qua main/IRQ/GPIO xác minh hướng trước mở ngay lúc lùi không tạo lệnh tiến chen giữa lùi và quay; đoạn quay từ800ms đến1giây, rồi dừng và tiến. Serial bị chặn vẫn xử lý đúng.

Nhóm autonomy bổ sung xác nhận sonar ngắt quay trước800ms vẫn dừng ngay và giữ bước quay qua phục hồi; phía trước50cm nhưng hai bên20cm thì chờ, không tiến hoặc thêm đoạn lùi; khi một bên mở thì quay. Nhóm này đã được chạy lại trong toàn bộ30 lượt của bản v4. Các test giữ lỗi IR, sát bên, giới hạn lùi/quay và hồi phục tiếp tục đạt.

## Hiệu chỉnh quay v4 — 03/11/2026

Tăng kTurnMinUs từ400.000 lên800.000 micro giây; giữ kTurnMaxUs=1.000.000 và bảo vệ tại995.000. Kiểm tra GPIO4/5/6/7: trái=0/1/1/0, phải=1/0/0/1. Test runtime xác nhận không ghi lại chân khi lặp lệnh quay và gọi watchdog trong800ms. Hai ca turn_hold giữ liên tục995.150 micro giây trong mô phỏng vòng lặp chính, kể cả Serial bị nghẽn. Test hai mẫu trống xác nhận chưa dừng ở596ms và ngay trước800ms; dừng khi đủ800ms.

Một ca kiểm tra cũ nhảy thời gian800ms làm mẫu sonar quá hạn; đã thay bằng cấp mẫu liên tục để kiểm tra thời gian quay mà không vô tình kích phục hồi cảm biến. Thời gian chờ trong ca tích hợp được cập nhật để chứa cả quay800ms, dừng200ms và quét mới. Các bảo vệ cảm biến, IR và giới hạn vẫn được kiểm tra.
