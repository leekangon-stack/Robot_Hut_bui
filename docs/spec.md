# Đặc tả hiện hành — autonomy-v4

Cập nhật 04/11/2026. Mặc định bật lùi và vận hành tự động. Bản này thay các quy tắc trước về: lùi trước mọi lần quay, khóa sát bên đứng chờ vô hạn, chờ đường 3 giây, ngân sách lùi chỉ nạp sau 2 giây tiến liên tục. Sơ đồ, lý do và nguồn nghiên cứu: [thiết kế](autonomy_design.md).

Chưa thử bản này trên robot thật. Các tham số ghi bên dưới là giá trị ban đầu, cần hiệu chỉnh bằng chuyển động thật.

## Trạng thái và hành vi

| Trạng thái | Hành vi |
|---|---|
| BOOT_WAIT | Motor dừng ít nhất 5 giây; sonar và IR vẫn hoạt động |
| RUNNING | Bắt đầu tiến khi C≥35, L/R>15 cm và không còn bước quay sau lùi; tiếp tục khi C>30, L/R>15 cm |
| ASSESS | Dừng; yêu cầu đủ mẫu mới (kích sau mốc phanh) trước khi chọn hành động |
| SETTLING | Dừng ít nhất 200 ms. Với cấu hình mặc định, phanh 200 ms bắt đầu ngay khi dừng từ chuyển động tiến |
| REVERSING | Lùi ngắn khi C≤18, hoặc khi không bên nào ≥30 cm để quay; còn ngân sách lùi |
| TURN_LEFT/RIGHT | Chọn bên ≥30 cm; giữ hướng nếu còn đủ chỗ; đổi hướng nếu thử nhiều lần không thoát |
| SIDE_BLOCKED | Bất kỳ bên ≤15 cm: dừng, phanh, rồi tự thoát (xem mục khóa sát bên). Khi đang di chuyển thoát, log hiện NAV=SIDE_BLOCKED cùng MOTOR=TURN_* hoặc REVERSE |
| RECOVERING | Motor dừng; xác nhận cảm biến và tự thử lại nếu hết hạn |
| WAIT_FOR_PATH | Dừng 1 giây rồi xét bộ đo mới và cấp lại lượt quay; không cần RESET |
| FAULT_HELD | IR giữ lỗi; CONTROL_TIMEOUT được cổng motor chặn và main hiển thị trạng thái này |

## Quay trước, lùi sau

Khi bị chặn phía trước (C≤30 lúc đang tiến, hoặc C<35 lúc bắt đầu tiến), robot dừng, phanh đủ 200 ms, rồi cần một bộ đo kích sau mốc phanh. Sau đó:

1. C≤18: lùi ngắn rồi quay (không cố quay vào vật quá gần).
2. C>18 và có bên ≥30 cm: **quay luôn, không lùi**.
3. C>18 và không bên nào ≥30 cm: lùi ngắn (hố kín cần khoảng quay).
4. C≥35 mà cờ bắt buộc quay còn bật và không có bên ≥30: WAIT_FOR_PATH, xem bên dưới.

Bắt đầu lùi (bình thường hoặc để thoát khóa sát bên) đặt cờ bắt buộc quay. Sau lùi, nếu C>18 và có bên ≥30 cm thì quay dù C đã ≥35 cm; không đi thẳng vì mới tạo khoảng cách, chưa đổi hướng. Cờ xóa khi đoạn quay kết thúc bình thường (đường trống hoặc hết giờ), hoặc khi một chu kỳ WAIT_FOR_PATH kết thúc. Cờ được giữ qua lỗi sonar và sát bên.

Cấu hình tắt lùi (`BootDrive(ranges, false)`): không có phanh 200 ms sớm, không lùi; C≤10 vẫn giữ FRONT_TOO_CLOSE.

## Khóa sát bên và thoát khóa

Mẫu hợp lệ L hoặc R ≤15 cm ngắt mọi chuyển động. Trước đây khóa này cấm cả chuyển động thoát nên robot đã nằm trong vùng cấm sẽ đứng im vĩnh viễn (log 04/11/2026: R=11–12 cm, đứng im hết log). Hành vi hiện hành:

1. Dừng ngay, phanh đủ 200 ms.
2. Cần một bộ đo mới kích sau mốc phanh. Nếu cả hai bên >18 cm thì nhả khóa và đánh giá bình thường.
3. Nếu còn bên ≤18 cm thì chạy **một đoạn thoát ngắn**:
   - Quay **xa bên bị chặn** (tối đa 500 ms), chỉ khi đúng một bên bị chặn, bên kia ≥30 cm và C>18.
   - Hoặc lùi ngắn (tối đa 200 ms, STOP tại 198 ms), khi còn ngân sách lùi.
   - Hai kiểu luân phiên: sau quay thì lùi, sau lùi thì quay. Cả hai bên bị chặn hoặc C≤18 thì chỉ lùi.
4. Dừng 200 ms, bộ đo mới, quay lại bước 2.

Điều kiện kết thúc đoạn thoát:

| Điều kiện | Kết quả |
|---|---|
| Hết giờ (500 ms quay, 198 ms lùi) | Dừng, phanh, đánh giá lại |
| Mẫu mới của bên bị chặn thấp hơn lúc bắt đầu hơn 3 cm (xấu đi) | Dừng ngay, không cần tối thiểu |
| Mẫu mới của bên kia thấp hơn lúc bắt đầu hơn 3 cm | Dừng ngay |
| Khi quay: mẫu mới phía trước ≤18 cm | Dừng ngay |
| Sau ít nhất 150 ms, mẫu mới của bên bị chặn >18 cm | Kết thúc, đánh giá lại |
| IR, sonar lỗi, CONTROL_TIMEOUT | Dừng như mọi chuyển động; đoạn bị ngắt không nối tiếp |

Trong lúc khóa, robot không bao giờ tiến và không quay về phía bị chặn. Đoạn lùi thoát dùng chung ngân sách lùi và đặt cờ bắt buộc quay; đoạn quay thoát không tính vào 8 đoạn quay và không đổi hướng giữ của lượt tránh. Đoạn thoát có thời hạn riêng cho bộ hẹn giờ motor.

## Thời hạn và xác nhận

- Lùi: mục tiêu tối đa 200 ms, bộ điều hướng phát STOP tại 198 ms, thời hạn bảo vệ 195 ms. Lùi bình thường kết thúc sớm nếu mẫu C kích trong đoạn lùi ≥35 cm.
- Quay: tối thiểu bình thường 800 ms, tối đa 1 giây, bảo vệ tại 995 ms. Chỉ kết thúc vì đường trống sau 800 ms và khi hai mẫu C khác thời điểm kích trong đoạn quay, liên tiếp ≥35 cm. Mẫu <35 cm xóa xác nhận; đọc lại cùng mẫu không tăng số xác nhận; đoạn mới xóa chuỗi.
- Các điều kiện sát bên, phía trước ≤18, IR, sonar lỗi ngắt trước bước xác nhận đường trống.
- Lệnh motor có tuổi ≥50 ms bị từ chối, giữ CONTROL_TIMEOUT. Motor đang chạy không được cập nhật ≥50 ms cũng giữ lỗi. Timer kiểm tra mỗi 5 ms; lỗi khởi tạo timer khóa motor.
- Lệnh lặp không gia hạn thời hạn cùng đoạn. Hết hạn đoạn thì STOP đến khi bộ điều hướng xác nhận dừng. Thời gian phần mềm không phải bảo đảm bánh đứng hẳn nếu CPU/bộ lập lịch ngừng hoạt động.

## Ngân sách, chờ và phục hồi

- **Quay:** tối đa 8 đoạn thông thường và 8 đoạn bị sonar ngắt (tính riêng). Hết ngân sách chuyển WAIT_FOR_PATH. Cuối chu kỳ chờ 1 giây, ngân sách quay được cấp lại và cờ bắt buộc quay bị bỏ; robot thử tiếp thay vì đứng chờ mãi.
- **Lùi:** tối đa 2 đoạn (đoạn bị ngắt và đoạn thoát khóa vẫn tính). Hai giây tiến liên tục xóa ngân sách. Ngoài ra ngân sách trả lại **1 đoạn mỗi 5 giây** (kiểm tra khi kết thúc WAIT_FOR_PATH và khi chọn đoạn thoát), nên lùi mù chỉ bị giới hạn tốc độ chứ không cạn vĩnh viễn.
- Sau hai đoạn quay chưa thấy đường, nếu cả hai bên ≥30 cm thì đổi hướng quay (đếm từ lần lùi gần nhất hoặc từ đầu lượt tránh). Không còn đoạn lùi bổ sung chỉ vì quay không thoát; lùi chỉ khi quá sát hoặc không có chỗ quay.
- Sonar kích tuần tự ≥65 ms, timeout 30 ms, dải hợp lệ 2–400 cm, mẫu >500 ms là cũ. Mất độ tin cậy thì dừng, xác nhận 3 mẫu mới liên tiếp/kênh trong cửa sổ 2 giây. Nếu thất bại, chờ 1 giây rồi gọi retryRecovery để mở cửa sổ mới; motor vẫn dừng. Khi sẵn sàng lại: dừng 200 ms và đo mới; không nối tiếp đoạn bị ngắt. Cơ chế này không xóa IR, khóa sát bên hay ngân sách.
- `RangeBank` dùng độc lập vẫn có trạng thái FaultHeld; chính bộ điều hướng chủ động yêu cầu thử lại. Mẫu trước cửa sổ mới không được dùng để xác nhận phục hồi.

## Những lúc robot vẫn đứng yên

Robot chủ động đứng yên (không phải lỗi) trong các trường hợp sau:

| Trường hợp | Thời gian |
|---|---|
| Phanh 200 ms và chờ bộ đo mới sau mỗi lần dừng | khoảng 0,4 s |
| Khóa sát bên mà không có chuyển động thoát an toàn: cả hai bên bị chặn và đã hết ngân sách lùi, hoặc tắt lùi | đến khi ngân sách lùi trả lại (tối đa khoảng 5 s) hoặc cảm biến đổi |
| Hết 8 đoạn quay chưa thấy đường | 1 giây rồi thử lại |
| Hết ngân sách lùi khi C≤18 | 1 giây mỗi chu kỳ, lùi lại tối đa 1 đoạn mỗi 5 giây |
| Sonar mất dữ liệu | đến khi xác nhận lại |
| 5 giây khởi động | cố định |
| IR báo mất sàn, CONTROL_TIMEOUT | đến RESET |

## Cấu hình và quan sát

Log có `FW=autonomy-v4`, NAV/MOTOR/STOP, L/C/R, IR, DIR/TURNS và `PINS=abcd` là mức thật của GPIO4..7 (a=GPIO4): tiến 1010, lùi 0101, quay trái 0110, quay phải 1001, dừng 0000. Nếu MOTOR và PINS không khớp thì lỗi nằm ở code; nếu khớp mà bánh vẫn yếu thì cần đo phần cứng. Log hữu hạn, không chặn motor, có thể mất sự kiện khi quá tải và báo LOG_DROPPED. Chưa có phản hồi encoder. [README](../README.md) ghi chân nối và cách vận hành.

Thời gian quay tối thiểu không áp dụng cho dừng bảo vệ. Nó không bảo đảm góc quay hoặc mô-men khi không có encoder; 800 ms là tham số trong kTurnMinUs.

Tham số thoát khóa nằm trong `include/boot_drive.hpp`: kEscapePivotMaxUs (500 ms), kEscapeMinUs (150 ms), kEscapeWorsenCm (3 cm), kReverseRefillUs (5 s), kNavigationRetryUs (1 s), kReverseTriggerCm (18 cm), kSideReleaseCm (18 cm).