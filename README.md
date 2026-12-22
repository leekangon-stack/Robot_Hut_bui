# Robot ESP32-S3 CV05 – robot hút bụi tự hành (zigzag + né phản xạ)

Cập nhật 29/11/2026 (bản v1.4 + xử lý mép rơi). Robot tự đi phủ sàn theo làn zigzag bằng MPU6050 và 3 siêu âm, tự dừng khi xong. Phần né vật cản phản xạ (autonomy-v4, mô tả ở nửa dưới tài liệu này) vẫn còn nguyên và được dùng làm dự phòng.

## Phần cứng

- ESP32-S3 DevKit (PlatformIO, Arduino framework).
- Khung chữ nhật 40 × 30 cm, thanh cản trước rộng ~34 cm, 2 bánh vi sai cách nhau 21 cm, trục bánh cách mép trước ~26 cm.
- L298N (giữ jumper ENA/ENB: động cơ chạy hết điện áp, chỉ ngắt một bánh vài ms để giữ thẳng), pin LiPo 3S 2200 mAh + mạch hạ áp cho ESP32/cảm biến.
- 3 siêu âm HC-SR04 trên thanh cản: giữa nhìn thẳng, hai bên chéo 45°.
- 1 cảm biến IR sàn LM393 ở giữa mép trước.
- MPU6050 (con quay) để giữ hướng làn và quay đúng góc.

| Thiết bị | Chân |
|---|---|
| L298N IN1–4 | GPIO4/5/6/7 (tiến `1010`, lùi `0101`, quay trái `0110`, quay phải `1001`, dừng `0000`) |
| HC-SR04 trái / giữa / phải | TRIG 10 / 11 / 12, ECHO 8 / 13 / 15 (ECHO qua chia áp 10k/20k) |
| IR sàn | GPIO16, INPUT_PULLUP (1 = không thấy sàn) |
| MPU6050 | SDA 17, SCL 18, địa chỉ 0x68 |

Không dùng GPIO19/20 (USB D−/D+).

## Robot làm gì từ lúc bật nguồn

| Giai đoạn | Hành vi |
|---|---|
| Bật nguồn | Đứng yên ~5 giây để hiệu chuẩn MPU6050 (hỏng thì thử lại, tối đa 3 lần). Dòng log đầu tiên `BOOT RESET=...` cho biết lý do khởi động. Nếu là `BROWNOUT` (sụt nguồn) thì robot **đứng yên** tới khi tắt/bật nguồn (`ROBOT_BROWNOUT_HOLD`). |
| Chạy làn | Chạy thẳng, dừng khi phía trước còn 22 cm. Tự giữ thẳng bằng MPU6050: lệch thì ngắt bánh nhanh hơn vài ms (22/12, log `HOLD ...`). Vẫn lệch tới 8° thì dừng và quay lại đúng hướng làn. Vật áp sát nhanh ở góc trước (`SIDE_CLOSING`) thì dừng làn sớm. |
| Chuyển làn | Quay 90°, tiến ngang một đoạn (`kZzShiftUs`), quay tiếp về làn ngược chiều. Không quay về phía tường bên đã thấy trong ~60 cm vừa đi. Cú quay nhỏ cần ít chỗ hơn cú quay lớn (13–21 cm theo siêu âm chéo). |
| Chỗ hẹp, ngõ cụt | Phanh rồi lùi thẳng theo đường vừa đi (tối đa 40 cm, không lệch quá 15°) tới khi đủ chỗ quay; hết cách thì giao cho né phản xạ. |
| Siêu âm mất tiếng vọng (`NUDGE`) | Đứng phục hồi ≥ 3 giây mà đúng 1 siêu âm im lặng: quay nhích 150 ms (tối đa 4 nhịp) để nó thấy lại. |
| Hết một vùng | Đi lang thang sang vùng khác; sau 3 vùng thì `DONE`. |
| Kẹt (`NO_MOTION`) | Lệnh tiến mà siêu âm giữa (đang đọc ≤ 60 cm) không đổi 8 cm trong 2 giây: dừng, lùi một nhịp 200 ms, thử lại làn. Kẹt 3 lần liền thì `DONE`. |
| Hết giờ (`TIME_LIMIT`) | Sau `ROBOT_MAX_RUN_MIN` phút (mặc định 10; chọn trên điện thoại 3 / 5 / 10) kể từ lúc bật nguồn hoặc bấm Chạy thì `DONE`. |
| `DONE` | Động cơ dừng hẳn tới khi RESET. Dòng `ZZ ... phase=DONE why=...` cho biết lý do: `REGION_DONE`, `EDGE_DONE`, `NO_MOTION`, `TIME_LIMIT`, `BROWNOUT`. |
| IR không thấy sàn (29/11) | Đang **chạy thẳng tới**: dừng → phanh 150 ms → lùi thẳng tới khi IR thấy sàn + thêm ~10 cm (tối đa 25 cm, không quá đoạn vừa chạy thẳng) → coi như tường phía trước, quay đi (log `CLIFF n=...`). Lùi xong vẫn báo, hoặc đang quay/lùi/đứng yên, hoặc 3 mép liền mà giữa không chạy thẳng được ~70 cm → dừng giữ lỗi (log `IR_HELD why=...`): thấy sàn lại 2 giây thì bấm Chạy / Tạm dừng để mở khoá, riêng "lùi xong vẫn báo" phải RESET (22/12). |
| MPU6050 hỏng | Đọc lỗi liên tục thì tự khởi động lại bus I2C (tối đa 3 lần); hỏng hẳn thì chỉ né phản xạ (không zigzag). |
| Điều khiển qua điện thoại (29/11) | Xem mục "Điều khiển qua điện thoại" bên dưới. Không có điện thoại thì robot vẫn tự chạy như trên. |

Giới hạn cần biết:

- `NO_MOTION` chỉ phát hiện khi có vật trong 60 cm phía trước (không có encoder bánh).
- Chỉ có **1 IR ở giữa mép trước**: khi robot chạy dọc theo một mép rơi (mép nằm giữa IR và bánh xe, trong 10,5 cm) thì bánh có thể lọt trước khi IR thấy. Dùng trên sàn phẳng; nếu có bậc/cầu thang thật cần thêm 2 IR gần hai bánh.
- Không có cảm biến phía sau: lùi luôn là chuyển động mù có giới hạn thời gian và quãng đường.
- Robot không đo được điện áp pin, không có bản đồ, không quay về chỗ sạc.
- Ngưỡng `NO_MOTION`, giới hạn thời gian chạy, `NUDGE` 150 ms, phần xử lý mép rơi và điều khiển qua điện thoại chưa thử trên sàn.

## Điều khiển qua điện thoại (29/11, chưa thử trên robot thật)

Bật robot, nối điện thoại vào WiFi `Robot Hutbui` (mật khẩu `robotcv05`), mở `http://192.168.4.1` (gõ đủ `http://`; nếu điện thoại báo "không có Internet" thì chọn giữ kết nối, hoặc tắt dữ liệu di động).

| Phần | Chức năng |
|---|---|
| Luôn hiện | Nút **DỪNG KHẨN** và dòng trạng thái (đang chạy / tạm dừng / dừng khẩn / xong / dừng hẳn cần reset). |
| Tab Chạy | **Chạy** = zigzag mới từ chỗ đang đứng (kể cả sau `DONE`, trừ sau `BROWNOUT` và khi dừng hẳn). **Tạm dừng** / **Tiếp tục** = đi tiếp làn đang dở; nếu đã lái tay thì bắt đầu zigzag mới. Chọn chế độ **Zigzag** / **Né vật cản** (22/12): đang chạy mà đổi thì robot tạm dừng, bấm Chạy mới đi; bật nguồn luôn là Zigzag. Chọn thời gian chạy 3 / 5 / 10 phút, lưu trong bộ nhớ ESP32; thời gian tạm dừng và lái tay không tính. |
| Tab Lái tay | Giữ nút để chạy, thả là dừng. Tiến và quay vẫn bị siêu âm chặn (trước ≤ 22 cm, bên ≤ 13 cm, góc quay ≤ 10 cm). Lùi: mỗi lần bấm 1 nhịp 200 ms (~7 cm). Đổi hướng thì robot dừng 150 ms trước. Đang chạy zigzag mà bấm nút lái thì robot tự tạm dừng. Mất kết nối 0,3 giây thì dừng. Gặp mép khi lái tay: robot tự lùi, nút tiến bị khoá tới khi quay. |
| Tab Log | Tự đọc log, hiện lỗi bằng tiếng Việt kèm cách xử lý (IR dừng hẳn, sụt nguồn, lỗi chương trình, CONTROL_TIMEOUT, siêu âm mất tín hiệu/hỏng, MPU lỗi, kẹt bánh, quay kẹt) và đoạn log quanh lỗi. Có Tải về, Chép lỗi, log đầy đủ (lọc, đánh dấu, xoá). |

Chỉ một điện thoại được điều khiển (máy mở trang trước; máy đó im lặng 5 giây thì máy khác nhận). Máy khác chỉ xem, nhưng nút dừng khẩn dùng được ở mọi máy. Đang dừng khẩn thì lái tay bị khoá; bấm Tạm dừng để mở khoá mà không chạy. Mọi lệnh từ điện thoại vẫn đi qua lớp an toàn (siêu âm, IR, watchdog, deadline). Log robot có thêm dòng `REMOTE ESTOP/PAUSE/RESUME/RUN/TIME`, `RUN_LIMIT min=` lúc khởi động.

## Cấu hình (`include/robot_mode.hpp`)

| Tên | Mặc định | Ý nghĩa |
|---|---|---|
| `ROBOT_ZIGZAG_MODE` | 1 | 1 = zigzag, 0 = chỉ né phản xạ |
| `ROBOT_MAX_RUN_MIN` | 10 | Số phút chạy tối đa khi chưa chọn trên điện thoại (0 = không giới hạn, tối đa 70) |
| `ROBOT_IR_ENABLED` | 1 | 1 = dùng IR sàn (dừng / lùi khỏi mép). 0 = bỏ qua IR (khi cảm biến hỏng): **không chống rơi**, chỉ chạy sàn phẳng; log `IR_DISABLED` |
| `ROBOT_BROWNOUT_HOLD` | 1 | 1 = khởi động sau `BROWNOUT` thì đứng yên tới khi tắt/bật nguồn; 0 = chạy như thường |
| `ROBOT_WIFI_LOG` | 1 | 1 = phát WiFi `Robot Hutbui` (mật khẩu `robotcv05`), trang điều khiển + log ở http://192.168.4.1; 0 = tắt WiFi (không điều khiển điện thoại) |
| `ROBOT_WIFI_TX_QDBM` | 34 | Công suất phát WiFi (34 = 8,5 dBm, thấp để giảm sụt áp) |

## Cấu trúc code

| File | Vai trò |
|---|---|
| `src/main.cpp` | `setup`/`loop`, chọn chế độ theo `robot_mode.hpp` |
| `zigzag.*` | Đi zigzag theo hướng MPU, kiểm tra chỗ quay, lùi thoát, `NO_MOTION`, `DONE` |
| `boot_drive.*` | Né vật cản phản xạ (dự phòng) |
| `turn_controller.*` | Quay tới góc bằng con quay |
| `yaw_tracker.*`, `imu_runtime.*` | MPU6050: hiệu chuẩn, tích phân hướng, khởi động lại I2C |
| `safety_interlock.hpp`, `safety_runtime.*` | Lớp an toàn: watchdog 5 ms, lệnh quá 50 ms bị dừng, deadline cho chuyển động mù, IR / lùi khỏi mép |
| `range_bank.*`, `sonar_*`, `sonar_nudge.hpp` | Siêu âm: 3 mẫu hợp lệ mới cho chạy, phục hồi, `NUDGE` |
| `status_logger.*`, `log_ring.hpp`, `wifi_log.*`, `wifi_log_page.hpp` | Log không chặn qua Serial và trang WiFi; API điều khiển `/s` `/c` `/d` |
| `remote_control.hpp` | Điều khiển qua điện thoại: dừng khẩn, tạm dừng, lái tay giữ nút, khoá một máy |

## Kiểm tra trước khi nạp

1. `python tests/run_tests.py`
2. `python tests/run_imu_tests.py` (test kịch bản zigzag và mô phỏng 2D; phải `bumpF=0 bumpR=0 bumpT=0/..`, `stall=0`, `hard=0/..` ở các kịch bản siêu âm 45°, và bậc dọc tường `wheelOverHole=0ms`)
3. Build: `& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run`
4. Nạp: thêm `-t upload`. Kê bánh khi nạp vì robot tự chạy sau 5 giây.

Mô phỏng 2D (10 phút, v1.4): phòng trống 3 × 2,5 m 69,7 %, 4,5 × 3,5 m 74,0 %, phòng có đồ 34,2 %, xuất phát lệch 20° 60,3 %, bậc dọc tường 67,9 % (12 lần lùi khỏi mép, không bánh nào lọt). Không va chạm ở mọi kịch bản siêu âm 45°.

## Đã thử trên sàn

- **12/11 (v5.2 + WiFi log):** WiFi log chạy được; 4 làn liền mạch, lệch hướng 1–2°. Robot tự khởi động lại khi động cơ bật – nghi pin 3S lệch cell (3,88 / 3,78 / 3,96 V).
- **16/11 (v1.0, 4 log):** `BOOT RESET=POWERON` mọi lần, `NO_RISE` = 0. Chạy tới 175 s / 12 làn, `EDGE_DONE` và lùi thoát ngõ cụt đúng, `NO_MOTION` bắt kẹt thật 2 lần. Lỗi tìm thấy (siêu âm chạm vật đứng chờ, vật ở góc mù, vật bên không được nhớ) → sửa ở v1.1.
- **19/11 (v1.2, 2 phiên):** 2 lần lùi thoát rồi chuyển làn đúng; không cú quay nào bắt đầu khi phía quay < 21 cm. Còn 2 lần `BROWNOUT` (pin/nguồn) → v1.4 thêm `ROBOT_BROWNOUT_HOLD`.
- **v1.3, v1.4 và xử lý mép rơi (29/11): chưa thử trên sàn.**

## Nghiệm thu trên sàn (việc còn lại)

- Sạc cân bằng pin trước (các cell lệch < 0,05 V).
- Phòng trống, sát tường, ngõ cụt: mỗi kịch bản ≥ 5 phút, không va chạm, không `BOOT RESET=BROWNOUT`, kết thúc bằng `DONE`.
- Chặn bánh bằng tay khi robot cách tường 30–50 cm: phải thấy `why=NO_MOTION` sau ~2 giây, robot lùi một nhịp rồi thử lại.
- Mép rơi: dán giấy/băng dính đen trên sàn (nếu LM393 coi màu đen là mất sàn) → robot lùi rồi quay, log `CLIFF n=1`. Rút dây IR khi đang tiến → lùi tối đa ~25 cm rồi dừng hẳn, log `IR_HELD why=STILL_NO_FLOOR`.
- Điện thoại: dừng khẩn khi đang chạy; tạm dừng rồi tiếp tục; lái tay (giữ/thả, tắt WiFi điện thoại khi đang giữ nút → robot dừng ≤ 0,3 s); mở trang trên 2 điện thoại (máy 2 chỉ xem); đổi thời gian rồi tắt/bật nguồn xem còn nhớ. Nếu lái tay bị giật cục (lệnh tới chậm hơn 0,3 s) thì báo lại để chỉnh.
- Đo khoảng cách giữa các làn và bề rộng vệt lau → chỉnh `kZzShiftUs`.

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
| IR báo mất sàn hoặc CONTROL_TIMEOUT | CONTROL_TIMEOUT: dừng giữ lỗi. IR: khi đang tiến thì lùi khỏi mép rồi quay (29/11, xem bảng zigzag); các trường hợp khác dừng giữ lỗi; đặt robot xuống sàn 2 giây rồi bấm Chạy (hoặc Tạm dừng) để mở khoá, riêng `STILL_NO_FLOOR` phải RESET (22/12). Nhấc robot khi đang tạm dừng / dừng khẩn / xong thì không khoá, chỉ chờ thấy sàn lại |

Tối đa 2 đoạn lùi (tính cả đoạn bị ngắt và đoạn thoát khóa) và 8 đoạn quay thông thường trong một lần tránh; quay bị sonar ngắt có ngân sách riêng 8. Hai giây tiến liên tục xóa ngân sách; ngoài ra ngân sách lùi trả lại 1 đoạn mỗi 5 giây và ngân sách quay được cấp lại sau mỗi chu kỳ chờ 1 giây. Vì vậy robot không đứng chờ vô hạn, còn lùi mù vẫn bị giới hạn tốc độ vào vùng sau chưa quan sát.

“Vận hành liên tục” nghĩa là chương trình luôn theo dõi và tự quyết định. Robot vẫn chủ động đứng yên khi: phanh 200 ms sau mỗi lần dừng, cả hai bên bị chặn và hết ngân sách lùi (đến khi ngân sách trả lại), tắt lùi mà không có chuyển động thoát an toàn, sonar mất dữ liệu, 5 giây khởi động, IR hoặc CONTROL_TIMEOUT. Robot hiện đi theo phản ứng tránh vật cản, chưa có bản đồ, vị trí đích, encoder, góc quay đo được hay bảo đảm phủ sạch phòng.

## Nạp và sử dụng

Mở thư mục có `platformio.ini`, dùng PlatformIO **Upload**, sau đó cấp nguồn cho robot. Chương trình tự hoạt động sau khoảng khởi động 5 giây khi đủ điều kiện. Không cần mở máy tính/Serial để robot chạy. Kê bánh khi nạp vì chương trình tự chạy khi khởi động; RESET không phải nút giữ dừng.

Mở Monitor 115200 (hoặc trang WiFi http://192.168.4.1) khi cần xem trạng thái. Dòng `FW=autonomy-v4` (tên cũ, vẫn giữ trong bản hiện tại) giúp xác nhận đã nạp đúng họ firmware. Các trạng thái chính: RUNNING, REVERSING, TURN_LEFT/RIGHT, SETTLING, SIDE_BLOCKED, RECOVERING, WAIT_FOR_PATH. `AUTO_RETRY`/`AUTO_RECHECK` không yêu cầu RESET. MOTOR là lệnh GPIO, không phải phản hồi đo bánh.

Mỗi dòng log có `PINS=abcd`: mức thật của GPIO4, 5, 6, 7 đọc lại tại ESP32. Tiến `1010`, lùi `0101`, quay trái `0110`, quay phải `1001`, dừng `0000`. Nếu MOTOR và PINS không khớp thì lỗi ở code; nếu khớp mà bánh vẫn yếu thì cần đo phần cứng (điện áp tại OUT1–OUT4, ma sát, nguồn). Để biết bản có thoát khóa sát bên đã chạy, tìm `NAV=SIDE_BLOCKED` đi cùng `MOTOR=TURN_LEFT/TURN_RIGHT/REVERSE`; nếu `NAV=SIDE_BLOCKED MOTOR=STOP` kéo dài hơn khoảng 6 giây thì cần xem lại.

## Phần cứng (chế độ né)

| Thiết bị | Chân |
|---|---|
| L298N IN1–4 | GPIO4/5/6/7; OUT1/2 trái, OUT3/4 phải |
| HC-SR04 trái | TRIG10, ECHO8 qua chia áp |
| HC-SR04 giữa | TRIG11, ECHO13 qua chia áp |
| HC-SR04 phải | TRIG12, ECHO15 qua chia áp |
| IR | OUT16 INPUT_PULLUP, VCC3V3, GND chung |

HC-SR04 VCC5V; ECHO qua 10kΩ tới GPIO, điểm GPIO qua 20kΩ xuống GND. Nếu dây ECHO trái thực tế ở GPIO14, chỉnh `src/sonar_runtime.cpp` khớp dây. Giữ cấu hình nguồn/jumper ENA/ENB đã dùng; bản này không đổi chân nối hoặc bổ sung PWM.

Tiến: IN1/3 HIGH; lùi: IN2/4 HIGH; trái: IN2/3 HIGH; phải: IN1/4 HIGH; STOP: cả bốn LOW. Không đảo thuật toán để che motor đấu ngược.

Robot chưa quan sát phía sau và không có chống rơi phía sau (IR sàn chỉ ở giữa mép trước). Phạm vi sử dụng phù hợp hiện tại là sàn phẳng, vùng sau đủ trống, có giám sát. Lần đầu thử thoát khóa sát bên cần có người đứng cạnh: khi quay tại chỗ, đuôi có thể quét vào vật mà cảm biến không thấy. Không có căn cứ khẳng định phần mềm đã loại bỏ mọi nguyên nhân robot quay nhích hoặc thiếu lực.

## Tài liệu và xác minh phần mềm

- [Thiết kế, nghiên cứu và lựa chọn triển khai](docs/autonomy_design.md).
- [Đặc tả hiện hành](docs/spec.md), [tiến độ](docs/project_status.md), [rủi ro](docs/risk_review.md).
- [Kết quả build và kiểm thử](docs/validation_current.md): 13 nhóm và 17 kịch bản bổ sung (30 lượt). Tệp đó ghi kết quả của bản 04/11/2026 (cũ); kết quả hiện tại xem mục "Kiểm tra trước khi nạp" ở đầu README. Kiểm thử chạy trên máy, không bắt người vận hành RESET từng bài.
- [Hồ sơ CV cũ](docs/cv_history.md): chỉ lưu lịch sử, không ghi đè hành vi autonomy-v4.

Lệnh dành cho phát triển: `python tests/run_tests.py`, `platformio run`. Tham số điều hướng ở `include/boot_drive.hpp`; dùng `BootDrive(ranges, false)` chỉ khi cần tắt lùi (cấu hình mặc định bật lùi). Cấu hình tắt lùi vẫn có thoát khóa sát bên bằng quay xa, nhưng không lùi và không phanh 200 ms sớm.

Tham số thoát khóa và chờ cần hiệu chỉnh trên robot thật: `kEscapePivotMaxUs` (500 ms), `kEscapeMinUs` (150 ms), `kEscapeWorsenCm` (3 cm), `kReverseRefillUs` (5 s), `kNavigationRetryUs` (1 s), `kReverseTriggerCm` (18 cm), `kSideReleaseCm` (18 cm).

## Sửa chống tiến–lùi tại chỗ

Từ autonomy-v3, bắt đầu lùi sẽ ghi nhớ bước quay bắt buộc. Khoảng cách tăng sau lùi không xóa bước này; lỗi sonar hoặc sát bên ngắt quay cũng không xóa. Chỉ khi một đoạn quay hoàn tất bình thường (hoặc một chu kỳ chờ đường 1 giây kết thúc) mới cho xét tiến. Nếu phía trước đã trống nhưng không có bên nào ≥30 cm để quay, robot chờ 1 giây rồi tiến, không lùi tiếp chỉ để cố quay. Dừng 200 ms và đo mới giữa lùi/quay vẫn được giữ.

## Hiệu chỉnh quay ngày 03/11/2026

Bản v4 tăng mức quay tối thiểu 400→800 ms, chưa dùng MPU6050. Hai bánh được điều khiển ngược chiều: trái IN1..4=0/1/1/0, phải=1/0/0/1. Lệnh được giữ liên tục, không tạo PWM hoặc ngắt chân ở mỗi vòng lặp. Thời gian dài hơn không tăng điện áp/mô-men và chưa xác nhận góc 90°. Người vận hành quan sát quay đầu tiên khi gặp vật có thể đạt khoảng 60–70° (ước lượng bằng mắt, chưa đo). Nếu vẫn chỉ nhích, đối chiếu NAV/MOTOR/STOP/PINS: dừng trước 800 ms có thể do sonar/IR/sát bên/watchdog; nếu lệnh quay được giữ và PINS khớp mà bánh không quay tương ứng thì cần kiểm tra dây motor, ENA/ENB, nguồn và tải cơ khí.