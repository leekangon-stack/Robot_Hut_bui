# Đặc tả hiện hành — autonomy-v4

Ngày 03/11/2026. Mặc định bật lùi và vận hành tự động. Tài liệu này thay các quy tắc RESET sau lỗi sonar/hết lượt tránh và ngưỡng nhả lùi 25 cm của bản trước. Sơ đồ, lý do và nguồn nghiên cứu: [thiết kế](autonomy_design.md).

## Trạng thái và hành vi

| Trạng thái | Hành vi |
|---|---|
| BOOT_WAIT | Motor dừng ít nhất 5 giây; sonar và IR vẫn hoạt động |
| RUNNING | Bắt đầu tiến khi C≥35, L/R>15 cm và không còn bước quay sau lùi; tiếp tục khi C>30, L/R>15 cm |
| ASSESS | Dừng; yêu cầu đủ mẫu mới sau mốc dừng trước chọn hành động |
| SETTLING | Dừng ít nhất 200 ms; chỉ dùng bộ mẫu kích sau mốc ổn định |
| REVERSING | Lùi ngắn trước quay khi C≤30, chưa lùi tạo khoảng và còn ngân sách; C≤18 cũng yêu cầu lùi nếu có thể |
| TURN_LEFT/RIGHT | Chọn bên ≥30 cm; giữ hướng nếu còn đủ chỗ, có đổi hướng khi thử nhiều lần không thoát |
| SIDE_BLOCKED | Bất kỳ bên ≤15 cm dừng mọi chuyển động; nhả khi cả hai >18 cm và đủ ổn định/mẫu mới |
| RECOVERING | Motor dừng; xác nhận cảm biến và tự thử lại nếu hết hạn |
| WAIT_FOR_PATH | Hết lượt hoặc chưa thoát được; dừng 3 giây rồi xét bộ đo mới, không cần RESET khi đường đã mở |
| FAULT_HELD | IR giữ lỗi; CONTROL_TIMEOUT được cổng motor chặn và main hiển thị trạng thái này |

Bắt đầu lùi đặt cờ bắt buộc quay. Sau lùi, nếu C>18 và có bên ≥30 cm thì quay dù C đã ≥35 cm; không đi thẳng vì chỉ mới tạo khoảng cách, chưa đổi hướng. Nếu C≥35 nhưng không có hướng quay đủ chỗ thì chờ, không lùi thêm hoặc tiến. Cờ chỉ xóa khi đoạn quay kết thúc bình thường; giữ qua lỗi sonar, sát bên và chờ đường. Trước quá gần sau hai đoạn lùi thì giữ chờ, không quay liều hoặc lùi thêm.

## Thời hạn và xác nhận

- Lùi: mục tiêu tối đa 200 ms, bộ điều hướng phát STOP tại 198 ms, thời hạn bảo vệ 195 ms. Kết thúc sớm nếu mẫu C kích trong đoạn lùi ≥35 cm.
- Quay: tối thiểu bình thường 800 ms, tối đa 1 giây, bảo vệ tại 995 ms. Chỉ kết thúc vì đường trống sau 800 ms và khi hai mẫu C khác thời điểm kích trong đoạn quay, liên tiếp ≥35 cm. Mẫu <35 cm xóa xác nhận; đọc lại cùng mẫu không tăng số xác nhận; đoạn mới xóa chuỗi.
- Các điều kiện sát bên, phía trước ≤18, IR, sonar lỗi ngắt trước bước xác nhận đường trống.
- Lệnh motor có tuổi ≥50 ms bị từ chối, giữ CONTROL_TIMEOUT. Motor đang chạy không được cập nhật ≥50 ms cũng giữ lỗi. Timer kiểm tra mỗi 5 ms; lỗi khởi tạo timer khóa motor.
- Lệnh lặp không gia hạn thời hạn cùng đoạn. Hết hạn đoạn thì STOP đến khi bộ điều hướng xác nhận dừng. Thời gian phần mềm không phải bảo đảm bánh đứng hẳn nếu CPU/bộ lập lịch ngừng hoạt động.

## Ngân sách và phục hồi

Tối đa 2 đoạn lùi/lần tránh (đoạn bị ngắt vẫn tính), 8 đoạn quay thông thường, 8 đoạn quay bị sonar ngắt tính riêng. Hết ngân sách chuyển WAIT_FOR_PATH; không xóa ngân sách khi chờ, khi sonar phục hồi hoặc khi vừa tiến một chút. Chỉ 2 giây tiến liên tục mới xóa ngân sách/hướng giữ/cờ lùi.

Sau hai đoạn quay chưa tìm thấy đường, bỏ cờ đã lùi để cho phép lùi bổ sung nếu còn ngân sách. Sau hơn hai lần bắt đầu quay kể từ lùi gần nhất, nếu cả hai bên ≥30 cm thì đổi hướng và bắt đầu đếm hướng mới.

Sonar kích tuần tự ≥65 ms, timeout 30 ms, dải hợp lệ 2–400 cm, mẫu >500 ms là cũ. Mất độ tin cậy thì dừng, xác nhận 3 mẫu mới liên tiếp/kênh trong cửa sổ 2 giây. Nếu thất bại, bộ điều hướng chờ 1 giây rồi gọi retryRecovery để mở cửa sổ mới; motor vẫn dừng. Khi sẵn sàng lại: dừng ổn định 200 ms và đo mới; không nối tiếp đoạn bị ngắt. Cơ chế retry không xóa IR hoặc ngân sách tránh.

RangeBank dùng độc lập vẫn có trạng thái FaultHeld; chính bộ điều hướng chủ động yêu cầu thử lại. Mẫu trước cửa sổ mới không được dùng để xác nhận phục hồi.

## Cấu hình và quan sát

`BootDrive(ranges, false)` tắt lùi; C≤10 vẫn giữ FRONT_TOO_CLOSE trong cấu hình này. Không có hướng quay thì chờ đường, không tự lùi. Main mặc định bật lùi.

Log có `FW=autonomy-v4`, NAV/MOTOR/STOP, L/C/R, IR, DIR/TURNS. Log hữu hạn, không chặn motor, có thể mất sự kiện khi quá tải và báo LOG_DROPPED. Chưa có phản hồi encoder. [README](../README.md) ghi chân nối và cách vận hành.

Thời gian quay tối thiểu không áp dụng cho dừng bảo vệ. Nó không bảo đảm góc quay hoặc mô-men khi không có encoder; 800 ms là tham số trong kTurnMinUs.
