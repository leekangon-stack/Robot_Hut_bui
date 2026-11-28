# Robot ESP32-S3 CV05 — bản v1.0 (zigzag + né phản xạ)

Cập nhật 14/11/2026. Robot tự đi phủ sàn theo làn zigzag bằng MPU6050 và 3 siêu âm, tự dừng khi xong. Phần né vật cản phản xạ (autonomy-v4, mô tả ở nửa dưới tài liệu này) vẫn còn nguyên và được dùng làm dự phòng.

## Robot làm gì từ lúc bật nguồn

| Giai đoạn | Hành vi |
|---|---|
| Bật nguồn | Đứng yên ~5 giây để hiệu chuẩn MPU6050 (hỏng thì thử lại, tối đa 3 lần). Dòng log đầu tiên `BOOT RESET=...` cho biết lý do lần khởi động này (`BROWNOUT` = sụt nguồn). |
| Chạy làn | Chạy thẳng, dừng khi phía trước còn 22 cm. Lệch hướng 8° thì dừng và quay lại đúng hướng làn. |
| Chuyển làn | Quay 90°, tiến ngang một đoạn (`kZzShiftUs`), quay tiếp về làn ngược chiều. Không quay về phía tường bên đã thấy trong 60 cm vừa đi. |
| Chỗ hẹp, ngõ cụt | Lùi thẳng theo đường vừa đi (tối đa 40 cm) tới khi đủ chỗ quay; hết cách thì giao cho né phản xạ. |
| Hết một vùng | Đi lang thang sang vùng khác; sau 3 vùng thì `DONE`. |
| Kẹt (`NO_MOTION`) | Lệnh tiến mà siêu âm giữa (đang đọc ≤ 60 cm) không đổi 8 cm trong 2 giây: dừng, lùi một nhịp 200 ms, thử lại làn. Kẹt 3 lần liền thì `DONE`. |
| Hết giờ (`TIME_LIMIT`) | Sau `ROBOT_MAX_RUN_MIN` phút (mặc định 15) kể từ lúc bật nguồn thì `DONE`. |
| `DONE` | Động cơ dừng hẳn tới khi RESET. Dòng `ZZ ... phase=DONE why=...` cho biết lý do: `REGION_DONE`, `EDGE_DONE`, `NO_MOTION`, `TIME_LIMIT`. |
| IR không thấy sàn (29/11) | Đang **chạy thẳng tới**: dừng → phanh 150 ms → lùi thẳng tới khi IR thấy sàn + thêm ~10 cm (tối đa 25 cm, không quá đoạn vừa chạy thẳng) → coi như tường phía trước, quay đi (log `CLIFF n=...`). Lùi xong vẫn báo, hoặc đang quay/lùi/đứng yên, hoặc 3 mép liền mà giữa không chạy thẳng được ~70 cm → dừng giữ lỗi tới khi RESET (log `IR_HELD why=...`). |
| MPU6050 hỏng | Chỉ né phản xạ (không zigzag). |

Giới hạn cần biết:

- `NO_MOTION` chỉ phát hiện khi có vật trong 60 cm phía trước. Kẹt giữa phòng trống (không có gì trong 60 cm) thì robot không biết, vì không có encoder bánh.
- Ngưỡng `NO_MOTION` và giới hạn 15 phút là số tính toán, chưa đo trên sàn.
- Robot không đo được điện áp pin, không có bản đồ, không quay về chỗ sạc, không điều khiển từ xa.
- Không có cảm biến phía sau: lùi luôn là chuyển động mù có giới hạn thời gian.

## Cấu hình (`include/robot_mode.hpp`)

| Tên | Mặc định | Ý nghĩa |
|---|---|---|
| `ROBOT_ZIGZAG_MODE` | 1 | 1 = zigzag, 0 = chỉ né phản xạ |
| `ROBOT_MAX_RUN_MIN` | 15 | Số phút chạy tối đa (0 = không giới hạn, tối đa 70) |
| `ROBOT_WIFI_LOG` | 1 | 1 = phát WiFi `Robot-CV05` (mật khẩu `robotcv05`), xem log ở http://192.168.4.1; 0 = tắt WiFi |

## Kiểm tra trước khi nạp

1. `python tests/run_tests.py`
2. `python tests/run_imu_tests.py` (có mô phỏng 2D zigzag; phải `bumpF=0 bumpR=0 bumpT=0/..` và `stall=0` ở các kịch bản siêu âm 45°)
3. Build: `& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run`
4. Nạp: thêm `-t upload`. Kê bánh khi nạp vì robot tự chạy sau 5 giây.

## Đã thử trên sàn (12/11, bản v5.2 + WiFi log, chưa có NO_MOTION)

- WiFi log chạy được: trang 192.168.4.1 nhận log, tải về, xoá log, báo robot khởi động lại.
- Siêu âm: 0 lần `NO_RISE` trong các log 12/11 (kể cả khi bật WiFi và động cơ cùng lúc).
- Một lần chạy 40 s: 4 làn zigzag liền mạch, lệch hướng làn 1–2°, lùi thoát cuối làn 3 đúng, hết vùng thì sang né phản xạ (`REGION_DONE`).
- **Lỗi còn lại – nguồn:** robot tự khởi động lại ngay khi động cơ bật (8 lần trong 2 log). Pin 3S đo lúc nghỉ 3,88 / 3,78 / 3,96 V (lệch 0,18 V, cell 2 yếu). Có cả khi chưa có WiFi. Bản d7f0d79 thêm dòng `BOOT RESET=...` để xác nhận là `BROWNOUT` – chưa chạy lại để xem. Xem mục "Nguồn điện" bên dưới.

## Nghiệm thu trên sàn (chưa làm với v1.0)

- Sạc cân bằng pin trước (các cell lệch < 0,05 V).
- Phòng trống, sát tường, ngõ cụt: mỗi kịch bản ≥ 5 phút, không va chạm, không `BOOT RESET=BROWNOUT`, kết thúc bằng `DONE`.
- Chặn bánh bằng tay khi robot cách tường 30–50 cm: phải thấy `why=NO_MOTION` sau ~2 giây, robot lùi một nhịp rồi thử lại.
- So sánh số lần `NO_RISE` khi `ROBOT_WIFI_LOG` 1 và 0.

## Nguồn điện

- Pin LiPo 3S 2200 mAh: đầy 12,6 V (4,20 V/cell). Dừng chạy và sạc khi có cell dưới 3,5 V lúc chạy (3,7 V lúc nghỉ). Luôn sạc chế độ BALANCE; cell lệch > 0,1 V là pin có vấn đề, pin phồng thì bỏ.
- Động cơ chạy hết điện áp (không PWM) nên lúc khởi động kéo dòng lớn. Nếu log có `BOOT RESET=BROWNOUT`:
  1. Siết lại domino L298N, mạch hạ áp, cổng nối pin; dây pin → L298N ngắn, to.
  2. Tụ 100 nF gốm hàn trên 2 chân mỗi động cơ; 1000 µF/16 V ở ngõ vào L298N; 470–1000 µF/10 V + 100 nF ở ngõ ra mạch hạ áp sát ESP32 (tụ hoá có cực).
  3. GND nối hình sao về một điểm.
  4. Chắc chắn nhất: cấp ESP32 bằng pin dự phòng USB riêng, **nối chung GND** với L298N.

# Chế độ né phản xạ (autonomy-v4, dùng làm dự phòng)

Cập nhật 04/11/2026. Firmware vận hành tự động: **bật nguồn → kiểm tra 5 giây → tiến → gặp vật thì dừng và quay (chỉ lùi khi quá sát) → tiếp tục đi**. Không cần lệnh Serial hoặc RESET sau mỗi lần tránh vật. Phần này đã chạy trên sàn nhiều lần (06–12/11) khi zigzag giao quyền; ngưỡng quay thoát khoá sát bên đổi thành 21 cm ở v5.2 (bảng dưới vẫn ghi ngưỡng quay thường 30 cm).

## Hoạt động

| Tình huống | Xử lý |
|---|---|
| Đường trống sau khởi động | Tự tiến khi giữa ≥35 cm, hai bên >15 cm, IR bình thường và sonar đủ dữ liệu |
| Đang tiến, giữa ≤30 cm | Dừng, phanh đủ 200 ms, rồi đo mới |
| Sau đo mới: giữa >18 cm và còn bên ≥30 cm | **Quay luôn, không lùi** |
| Giữa ≤18 cm, hoặc không bên nào ≥30 cm | Lùi ngắn (mục tiêu 200 ms, STOP tại 198 ms, bảo vệ tại 195 ms), dừng 200 ms, đo mới rồi quay |
| Sau lùi | Bắt buộc chọn bên ≥30 cm để quay khi trước >18 cm, kể cả trước đã ≥35 cm; chưa được tiến thẳng |
| Quay | Hai bánh đối chiều, tối thiểu bình thường 800 ms, giới hạn 1 giây (bảo vệ tại 995 ms); sau 800 ms, hai mẫu giữa mới liên tiếp ≥35 cm cho kết thúc quay sớm; nguy hiểm vẫn ngắt ngay |
| Sau quay | Dừng ít nhất 200 ms, đo mới rồi tiến hoặc tiếp tục tránh |
| Hai lần quay chưa tìm được đường | Khi cả hai bên ≥30 cm thì đổi hướng quay |
| Một bên ≤15 cm (khóa sát bên) | Dừng, phanh 200 ms, đo mới. Nếu còn bên ≤18 cm thì **tự thoát** bằng từng đoạn ngắn: quay xa bên bị chặn (tối đa 500 ms) hoặc lùi ngắn, luân phiên; mỗi đoạn bị cắt ngay nếu bên bị chặn xấu đi hơn 3 cm. Hết khóa khi cả hai bên >18 cm. Trong lúc khóa không bao giờ tiến hay quay về phía bị chặn |
| Hết 8 đoạn quay chưa thấy đường | Chờ 1 giây, cấp lại lượt quay và thử tiếp |
| Hết ngân sách lùi | Chờ rồi lùi lại 1 đoạn mỗi 5 giây; không lùi liên tục |
| Sonar lỗi | Dừng, phục hồi 2 giây; nếu thất bại thì chờ 1 giây rồi tự mở lại cửa sổ xác nhận mới |
| IR báo mất sàn hoặc CONTROL_TIMEOUT | CONTROL_TIMEOUT: dừng giữ lỗi. IR: khi đang tiến thì lùi khỏi mép rồi quay (29/11, xem bảng zigzag); các trường hợp khác dừng giữ lỗi tới khi RESET |

Tối đa 2 đoạn lùi (tính cả đoạn bị ngắt và đoạn thoát khóa) và 8 đoạn quay thông thường trong một lần tránh; quay bị sonar ngắt có ngân sách riêng 8. Hai giây tiến liên tục xóa ngân sách; ngoài ra ngân sách lùi trả lại 1 đoạn mỗi 5 giây và ngân sách quay được cấp lại sau mỗi chu kỳ chờ 1 giây. Vì vậy robot không đứng chờ vô hạn, còn lùi mù vẫn bị giới hạn tốc độ vào vùng sau chưa quan sát.

“Vận hành liên tục” nghĩa là chương trình luôn theo dõi và tự quyết định. Robot vẫn chủ động đứng yên khi: phanh 200 ms sau mỗi lần dừng, cả hai bên bị chặn và hết ngân sách lùi (đến khi ngân sách trả lại), tắt lùi mà không có chuyển động thoát an toàn, sonar mất dữ liệu, 5 giây khởi động, IR hoặc CONTROL_TIMEOUT. Robot hiện đi theo phản ứng tránh vật cản, chưa có bản đồ, vị trí đích, encoder, góc quay đo được hay bảo đảm phủ sạch phòng.

## Nạp và sử dụng

Mở thư mục có `platformio.ini`, dùng PlatformIO **Upload**, sau đó cấp nguồn cho robot. Chương trình tự hoạt động sau khoảng khởi động 5 giây khi đủ điều kiện. Không cần mở máy tính/Serial để robot chạy. Kê bánh khi nạp vì chương trình tự chạy khi khởi động; RESET không phải nút giữ dừng.

Mở Monitor 115200 (hoặc trang WiFi http://192.168.4.1) khi cần xem trạng thái. Dòng `FW=autonomy-v4` (tên cũ, vẫn giữ trong cả bản v1.0) giúp xác nhận đã nạp đúng họ firmware. Các trạng thái chính: RUNNING, REVERSING, TURN_LEFT/RIGHT, SETTLING, SIDE_BLOCKED, RECOVERING, WAIT_FOR_PATH. `AUTO_RETRY`/`AUTO_RECHECK` không yêu cầu RESET. MOTOR là lệnh GPIO, không phải phản hồi đo bánh.

Mỗi dòng log có `PINS=abcd`: mức thật của GPIO4, 5, 6, 7 đọc lại tại ESP32. Tiến `1010`, lùi `0101`, quay trái `0110`, quay phải `1001`, dừng `0000`. Nếu MOTOR và PINS không khớp thì lỗi ở code; nếu khớp mà bánh vẫn yếu thì cần đo phần cứng (điện áp tại OUT1–OUT4, ma sát, nguồn). Để biết bản có thoát khóa sát bên đã chạy, tìm `NAV=SIDE_BLOCKED` đi cùng `MOTOR=TURN_LEFT/TURN_RIGHT/REVERSE`; nếu `NAV=SIDE_BLOCKED MOTOR=STOP` kéo dài hơn khoảng 6 giây thì cần xem lại.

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

Robot chưa quan sát phía sau hoặc có chống rơi phía sau. Phạm vi sử dụng phù hợp hiện tại là sàn phẳng, vùng sau đủ trống, có giám sát. Lần đầu thử thoát khóa sát bên cần có người đứng cạnh: khi quay tại chỗ, đuôi có thể quét vào vật mà cảm biến không thấy. Không có căn cứ khẳng định phần mềm đã loại bỏ mọi nguyên nhân robot quay nhích hoặc thiếu lực.

## Tài liệu và xác minh phần mềm

- [Thiết kế, nghiên cứu và lựa chọn triển khai](docs/autonomy_design.md).
- [Đặc tả hiện hành](docs/spec.md), [tiến độ](docs/project_status.md), [rủi ro](docs/risk_review.md).
- [Kết quả build và kiểm thử](docs/validation_current.md): 13 nhóm và 17 kịch bản bổ sung (30 lượt). Số liệu và kết quả trong tệp đó cần được cập nhật sau khi chạy lại với bản 04/11/2026. Kiểm thử chạy trên máy, không bắt người vận hành RESET từng bài.
- [Hồ sơ CV cũ](docs/cv_history.md): chỉ lưu lịch sử, không ghi đè hành vi autonomy-v4.

Lệnh dành cho phát triển: `python tests/run_tests.py`, `platformio run`. Tham số điều hướng ở `include/boot_drive.hpp`; dùng `BootDrive(ranges, false)` chỉ khi cần tắt lùi (cấu hình mặc định bật lùi). Cấu hình tắt lùi vẫn có thoát khóa sát bên bằng quay xa, nhưng không lùi và không phanh 200 ms sớm.

Tham số thoát khóa và chờ cần hiệu chỉnh trên robot thật: `kEscapePivotMaxUs` (500 ms), `kEscapeMinUs` (150 ms), `kEscapeWorsenCm` (3 cm), `kReverseRefillUs` (5 s), `kNavigationRetryUs` (1 s), `kReverseTriggerCm` (18 cm), `kSideReleaseCm` (18 cm).

## Sửa chống tiến–lùi tại chỗ

Từ autonomy-v3, bắt đầu lùi sẽ ghi nhớ bước quay bắt buộc. Khoảng cách tăng sau lùi không xóa bước này; lỗi sonar hoặc sát bên ngắt quay cũng không xóa. Chỉ khi một đoạn quay hoàn tất bình thường (hoặc một chu kỳ chờ đường 1 giây kết thúc) mới cho xét tiến. Nếu phía trước đã trống nhưng không có bên nào ≥30 cm để quay, robot chờ 1 giây rồi tiến, không lùi tiếp chỉ để cố quay. Dừng 200 ms và đo mới giữa lùi/quay vẫn được giữ.

## Hiệu chỉnh quay ngày 03/11/2026

Bản v4 tăng mức quay tối thiểu 400→800 ms, chưa dùng MPU6050. Hai bánh được điều khiển ngược chiều: trái IN1..4=0/1/1/0, phải=1/0/0/1. Lệnh được giữ liên tục, không tạo PWM hoặc ngắt chân ở mỗi vòng lặp. Thời gian dài hơn không tăng điện áp/mô-men và chưa xác nhận góc 90°. Người vận hành quan sát quay đầu tiên khi gặp vật có thể đạt khoảng 60–70° (ước lượng bằng mắt, chưa đo). Nếu vẫn chỉ nhích, đối chiếu NAV/MOTOR/STOP/PINS: dừng trước 800 ms có thể do sonar/IR/sát bên/watchdog; nếu lệnh quay được giữ và PINS khớp mà bánh không quay tương ứng thì cần kiểm tra dây motor, ENA/ENB, nguồn và tải cơ khí.