# Robot hút bụi

Bản cuối dùng để báo cáo, cập nhật 25/12/2026.

Robot hút bụi tự chạy dùng ESP32-S3. Robot quét sàn theo làn song song (zigzag), giữ hướng bằng cảm biến góc MPU6050, tránh vật cản bằng 3 siêu âm và tự dừng khi hết giờ hoặc quét xong. Người dùng theo dõi và điều khiển robot bằng điện thoại qua WiFi của chính robot, không cần Internet.

## Chức năng chính

- Tự chạy zigzag: đi thẳng hết làn, quay 90°, tiến ngang một đoạn ngắn, quay 90° rồi chạy làn ngược lại.
- Tự giữ thẳng bằng MPU6050 khi đang tiến.
- Né vật cản, lùi lấy chỗ quay, tự tìm cách ra khỏi ngõ hẹp.
- Dừng và lùi khi cảm biến hồng ngoại không thấy sàn.
- Điều khiển qua điện thoại: chạy, tạm dừng, tiếp tục, dừng khẩn, lái tay, chọn chế độ, chọn thời gian 3 / 5 / 10 phút, xem lỗi và tải log.

## Phần cứng

| Bộ phận | Chi tiết |
|---|---|
| Vi điều khiển | ESP32-S3 DevKitC-1 |
| Khung | 40 × 30 cm, 2 bánh chủ động cách nhau 21 cm, 1 bánh tự do phía trước; trục bánh cách mép trước khoảng 26 cm |
| Mạch động cơ | L298N, giữ jumper ENA/ENB (động cơ chạy hết điện áp) |
| Siêu âm | 3 cảm biến HC-SR04 ở mép trước: giữa nhìn thẳng, trái và phải đặt chéo 45° |
| Cảm biến sàn | 1 cảm biến hồng ngoại LM393 ở giữa mép trước |
| Cảm biến góc | MPU6050 |
| Động cơ hút | Có, chương trình không điều khiển bật/tắt |
| Nguồn | Pin LiPo 3S 2200 mAh, mạch hạ áp cho ESP32 và cảm biến |

### Nối chân

| Thiết bị | Chân ESP32-S3 |
|---|---|
| L298N IN1 / IN2 (bánh trái, OUT1/2) | GPIO4 / GPIO5 |
| L298N IN3 / IN4 (bánh phải, OUT3/4) | GPIO6 / GPIO7 |
| Siêu âm trái | TRIG GPIO10, ECHO GPIO8 |
| Siêu âm giữa | TRIG GPIO11, ECHO GPIO13 |
| Siêu âm phải | TRIG GPIO12, ECHO GPIO15 |
| Hồng ngoại sàn | GPIO16 (mức cao = không thấy sàn), nguồn 3,3 V |
| MPU6050 | SDA GPIO17, SCL GPIO18, địa chỉ 0x68 |

- HC-SR04 dùng nguồn 5 V. Mỗi chân ECHO phải qua cầu chia áp: 10 kΩ nối tới GPIO, 20 kΩ từ GPIO xuống GND.
- Mọi thiết bị nối chung GND. Không dùng GPIO19/20 vì là chân USB.
- Động cơ trái đang đấu ngược dây, chương trình tự đảo lại (`ROBOT_LEFT_MOTOR_REVERSED 1`). Nếu đổi 2 dây ở OUT1/OUT2 thì đặt lại thành 0.

## Cách robot hoạt động

### Chế độ zigzag (mặc định)

| Giai đoạn | Robot làm gì |
|---|---|
| Bật nguồn | Đứng yên khoảng 5 giây để hiệu chuẩn MPU6050 (tối đa 3 lần, khoảng 10,5 giây), sau đó tự chạy |
| Chạy làn | Đi thẳng, dừng khi phía trước còn 20 cm hoặc một bên còn 13 cm. Lệch hướng thì ngắt bánh chạy nhanh hơn vài ms để về lại; vẫn lệch tới 8° thì dừng và quay về đúng hướng |
| Vật áp sát nhanh ở góc trước | Dừng làn sớm (`SIDE_CLOSING`) |
| Cuối làn | Quay 90° liền một mạch, tiến ngang 0,6 giây, quay thêm 90° để chạy làn ngược lại |
| Thiếu chỗ quay | Lùi từng nhịp 300 ms rồi quay, hoặc đổi sang phía còn trống |
| Ngõ hẹp | Quay đầu từng nấc 15°, xen kẽ tối đa 4 nhịp lùi; không được thì chuyển sang chế độ né vật cản để lùi ra |
| Một siêu âm im trên 3 giây | Quay nhích 150 ms để cảm biến bắt lại tín hiệu, tối đa 4 lần |
| Hết một vùng | Đi tìm vùng khác rồi chạy zigzag tiếp; xong vùng thứ 3 thì dừng |
| Bánh bị kẹt | Đang tiến mà khoảng cách phía trước không đổi trong 2 giây: dừng, lùi một nhịp, thử lại. Kẹt 3 lần liền thì dừng hẳn (`NO_MOTION`) |
| Hết giờ | Dừng sau 3, 5 hoặc 10 phút tuỳ chọn trên điện thoại (mặc định 10). Thời gian tạm dừng không tính |

Khi dừng xong (`DONE`), bấm **Chạy** trên điện thoại hoặc bật lại nguồn để chạy lần mới.

### Chế độ né vật cản

Robot chạy tự do và tránh vật theo số đo tức thời, không đi theo làn. Chế độ này được dùng trong 3 trường hợp: người dùng chọn trên điện thoại, zigzag bị kẹt hoặc đang tìm vùng mới, và khi MPU6050 bị lỗi.

| Tình huống | Xử lý |
|---|---|
| Trước ≥ 35 cm và hai bên > 15 cm | Đi thẳng |
| Trước ≤ 30 cm | Dừng 200 ms, đo lại |
| Trước > 18 cm và có một bên ≥ 30 cm | Quay 0,5–0,6 giây về phía trống |
| Trước ≤ 18 cm hoặc cả hai bên < 30 cm | Lùi một nhịp 300 ms, đo lại rồi quay |
| Một bên ≤ 15 cm | Quay nhích ra xa bên đó hoặc lùi, tới khi cả hai bên > 18 cm |
| Trước < 35 cm và cả hai bên < 30 cm (ngõ cụt) | Lùi thẳng từng nhịp, tối đa 8 nhịp liền, tới khi một bên đủ chỗ quay |

### Lớp an toàn

Mọi lệnh động cơ, kể cả lái tay, đều đi qua lớp an toàn:

- Robot chỉ bắt đầu chạy khi cả 3 siêu âm có 3 lần đo hợp lệ liên tiếp. Mất tín hiệu thì dừng và tự đo lại.
- Bộ định thời 5 ms kiểm tra liên tục. Lệnh động cơ không được làm mới trong 50 ms thì dừng.
- Lùi, tiến ngang và quay đều có giới hạn thời gian.
- Đang tiến mà hồng ngoại không thấy sàn: dừng, lùi tối đa khoảng 25 cm rồi quay đi. Lùi xong vẫn không thấy sàn, hoặc mất sàn khi đang quay, lùi hay đứng chờ: dừng hẳn.
- Khởi động lại vì sụt nguồn (`BROWNOUT`): đứng yên tới khi tắt rồi bật lại nguồn.

## Nạp chương trình

1. Cài [PlatformIO](https://platformio.org/) (VS Code hoặc dòng lệnh) và mở thư mục có `platformio.ini`.
2. Kê bánh lên khỏi sàn vì robot tự chạy sau khoảng 5 giây.
3. Biên dịch bằng PowerShell:

   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run
   ```

4. Nạp qua cáp USB:

   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -t upload
   ```

5. Xem log qua cáp USB khi cần:

   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor -b 115200
   ```

Bản này biên dịch thành công, dùng 26,5 % RAM và 25,0 % Flash.

## Sử dụng

1. Đặt robot trên sàn phẳng, cách tường và đồ vật ít nhất 15 cm, rồi bật nguồn.
2. Để robot đứng yên khoảng 5 giây. Sau đó robot tự chạy zigzag, không cần điện thoại.
3. Muốn điều khiển: nối điện thoại vào WiFi `Robot Hutbui`, mật khẩu `robotcv05`, rồi mở `http://192.168.4.1`. Nếu điện thoại báo không có Internet thì chọn giữ kết nối.

| Phần trên trang | Chức năng |
|---|---|
| Luôn hiện | Nút **DỪNG KHẨN** và dòng trạng thái |
| Tab Chạy | **Chạy** (bắt đầu lần mới), **Tạm dừng**, **Tiếp tục**; chọn chế độ Zigzag / Né vật cản; chọn 3 / 5 / 10 phút. Đổi chế độ khi đang chạy thì robot tạm dừng, bấm Chạy mới đi. Bật nguồn luôn là Zigzag |
| Tab Lái tay | Giữ nút để tiến hoặc quay, thả ra là dừng. Mỗi lần bấm lùi là một nhịp 300 ms (khoảng 9 cm). Siêu âm vẫn chặn khi trước ≤ 20 cm, bên ≤ 13 cm hoặc phía đang quay ≤ 10 cm. Mất kết nối 0,3 giây thì dừng. Không lái được khi đang hiệu chuẩn |
| Tab Log | Báo lỗi bằng tiếng Việt kèm cách xử lý, số làn, thời gian đã chạy; tải log về máy |

Mỗi lúc chỉ một điện thoại được điều khiển, máy khác chỉ xem. Nút dừng khẩn dùng được trên mọi máy.

### Khi robot dừng hẳn

| Trạng thái | Cách xử lý |
|---|---|
| Hồng ngoại không thấy sàn (`IR_HELD`) | Đặt robot xuống sàn, chờ 2 giây, bấm Chạy. Riêng `STILL_NO_FLOOR`: kiểm tra dây GPIO16 rồi nhấn RESET |
| `BROWNOUT` | Sạc hoặc kiểm tra pin, tắt rồi bật lại nguồn |
| `CONTROL_TIMEOUT` | Tải log về, nhấn RESET |
| MPU6050 báo `CAL_FAIL` hoặc `LOST` | Robot vẫn né vật cản được. Đặt đứng yên rồi bấm Chạy để hiệu chuẩn lại |
| MPU6050 báo `MISSING` | Kiểm tra dây SDA/SCL, tắt rồi bật lại nguồn |

## Cấu hình

Các lựa chọn nằm trong `include/robot_mode.hpp`:

| Tên | Giá trị | Ý nghĩa |
|---|---|---|
| `ROBOT_ZIGZAG_MODE` | 1 | 1 = có zigzag, 0 = chỉ né vật cản |
| `ROBOT_STRAIGHT_HOLD` | 1 | Tự giữ thẳng bằng MPU6050 |
| `ROBOT_MAX_RUN_MIN` | 10 | Số phút chạy tối đa khi chưa chọn trên điện thoại (0 = không giới hạn) |
| `ROBOT_IR_ENABLED` | 1 | Dùng hồng ngoại sàn. Đặt 0 thì robot không còn chống rơi |
| `ROBOT_BROWNOUT_HOLD` | 1 | Đứng yên sau khi sụt nguồn |
| `ROBOT_LEFT_MOTOR_REVERSED` | 1 | Đảo chiều động cơ trái bằng chương trình |
| `ROBOT_WIFI_LOG` | 1 | Bật WiFi và trang điều khiển |

Các ngưỡng chính của zigzag nằm trong `include/zigzag.hpp`, kèm lý do và số đo:

| Tên | Giá trị | Ý nghĩa |
|---|---|---|
| `kZzFrontStopCm` | 20 cm | Dừng làn khi phía trước còn chừng này |
| `kZzFrontStartCm` | 26 cm | Phía trước cần ít nhất chừng này để bắt đầu làn |
| `kZzSideStopCm` | 13 cm | Dừng làn khi một bên còn chừng này |
| `kZzPivotSideCm` | 21 cm | Chỗ trống cần có ở phía quay cho cú quay 90° |
| `kZzShiftUs` | 0,6 giây | Thời gian tiến ngang giữa hai làn |
| `kZzReverseUs` | 0,3 giây | Một nhịp lùi |
| `kZzRealignDeg` | 8° | Lệch tới mức này thì dừng và quay lại đúng hướng |

## Cấu trúc chương trình

| File | Vai trò |
|---|---|
| `src/main.cpp` | Khởi động, vòng lặp chính, nối các phần với nhau |
| `zigzag.*` | Chạy theo làn, chuyển làn, thoát chỗ hẹp, phát hiện kẹt bánh, dừng khi xong |
| `boot_drive.*` | Chế độ né vật cản |
| `turn_controller.*` | Quay tới đúng góc bằng MPU6050 |
| `straight_hold.hpp` | Tự giữ thẳng khi tiến |
| `imu_runtime.*`, `yaw_tracker.*` | Đọc và hiệu chuẩn MPU6050, tính góc |
| `sonar_runtime.*`, `sonar_sweep.*`, `range_bank.*`, `range_timing.hpp`, `sonar_nudge.hpp` | Đọc siêu âm, kiểm tra số đo, phục hồi khi mất tín hiệu |
| `safety_runtime.*`, `safety_interlock.hpp` | Lớp an toàn, điều khiển chân động cơ, xử lý mất sàn |
| `remote_control.hpp` | Xử lý lệnh từ điện thoại |
| `wifi_log.*`, `wifi_log_page.hpp` | WiFi và trang điều khiển |
| `status_logger.*`, `log_ring.hpp` | Ghi log mà không làm chậm vòng lặp |

File `.cpp` nằm trong `src/`, file `.hpp` nằm trong `include/`.

## Kết quả chạy thử

Lần chạy ngày 23/12/2026 với đúng bản này, chế độ zigzag, cài 3 phút, sàn rải vụn trắng (có video và log):

- Chạy 16 làn, tự dừng khi hết 3 phút.
- Từ làn 2 trở đi có 26 cú quay 90° liền một mạch, mỗi cú 1,2–1,8 giây.
- Phần lớn vụn trên sàn đã hết, còn sót vài hạt (quan sát trên video).
- Làn 1 mất khoảng 9 giây vì siêu âm phải báo nhầm có vật, robot tự chỉnh lại rồi chạy tiếp.
- Một lần góc robot vướng bánh xe của ghế, quay 3 lần không được; robot tự lùi và quay sang phía khác.

Số đo khi chạy thật trong quá trình hoàn thiện:

| Đại lượng | Kết quả | Ngày đo |
|---|---|---|
| Tốc độ tiến | 40–55 cm/s | 20/12 |
| Tốc độ quay tại chỗ | 110–150 °/s | 20–21/12 |
| Sai số góc sau khi quay | 105 / 108 cú quay lệch không quá 3° | 21/12 |
| Một nhịp lùi 300 ms | Khoảng 9 cm (đo bằng thước) | 20/12 |

## Giới hạn hiện tại

- Siêu âm đôi khi báo nhầm, khó thấy vật mảnh như chân ghế, và siêu âm chéo có thể không thấy bức tường chạy song song sát bên.
- Không có cảm biến phía sau, nên mỗi lần lùi đều bị giới hạn thời gian.
- Chỉ có một hồng ngoại ở giữa mép trước. Nếu robot chạy dọc mép bậc thì bánh có thể lọt trước khi cảm biến thấy, vì vậy chỉ dùng trên sàn phẳng.
- Ngõ rộng khoảng 60 cm: khi thử ngày 22/12 robot có lần quay đầu được, có lần không. Phần sửa sau đó chưa được thử lại trong ngõ.
- Không có encoder bánh xe, không có bản đồ, không đo được điện áp pin, không tự về chỗ sạc.

## Hướng phát triển

- Đo lại nhiều lần trước khi kết luận có vật cản ở bên cạnh.
- Thêm cảm biến khoảng cách hai bên hông và phía sau, thêm công tắc va chạm.
- Thêm hồng ngoại sàn gần hai bánh.
- Thêm encoder để biết quãng đường và chỉnh tốc độ từng bánh.
- Thêm mạch đo điện áp pin.

## Đọc log

Log xem được ở tab Log trên điện thoại hoặc qua cáp USB.

| Dòng | Ý nghĩa |
|---|---|
| `BOOT RESET=...` | Lý do khởi động: `POWERON` là bật nguồn bình thường, `BROWNOUT` là sụt nguồn |
| `FW=... L= C= R= ... YAW=` | Trạng thái mỗi 0,5 giây: siêu âm trái / giữa / phải (cm), lệnh động cơ, góc quay (quay trái là tăng) |
| `EVENT ...` | Robot vừa đổi trạng thái |
| `ZZ ... lane= ... why=` | Zigzag đổi bước: số làn và lý do gần nhất |
| `HOLD ...` | Kết quả giữ thẳng sau một đoạn tiến; `err` là độ lệch cuối đoạn, âm là lệch phải |
| `CLIFF ...` / `IR_HELD ...` | Đã lùi khỏi chỗ mất sàn / dừng hẳn vì không thấy sàn |
| `REMOTE ...` | Lệnh từ điện thoại |

`PINS=` là mức của 4 chân động cơ: tiến `1010`, lùi `0101`, quay trái `0110`, quay phải `1001`, dừng `0000`. Khi đang tiến, thỉnh thoảng thấy `0010` hoặc `1000` là lúc robot ngắt một bánh để giữ thẳng.

## Lưu ý về pin

- Pin 3S đầy là 12,6 V (4,20 V mỗi cell). Ngừng chạy và sạc khi có cell dưới 3,5 V lúc chạy hoặc 3,7 V lúc nghỉ.
- Luôn sạc ở chế độ cân bằng (BALANCE). Không dùng pin bị phồng hoặc có cell lệch trên 0,1 V.
- Nếu log báo `BROWNOUT`: kiểm tra pin, siết lại dây nguồn ở L298N và mạch hạ áp, gắn tụ lọc ở ngõ vào L298N và ngõ ra mạch hạ áp.

## Tài liệu khác

Thư mục `docs/` lưu hồ sơ thiết kế và kiểm tra của các bản trước (tháng 10 và 11/2026). Thư mục `tests/` là các bài kiểm tra trên máy tính dùng tới ngày 12/12/2026, chưa cập nhật theo ngưỡng của bản cuối. Khi hai thư mục này khác với README thì lấy README và mã nguồn làm chuẩn.
