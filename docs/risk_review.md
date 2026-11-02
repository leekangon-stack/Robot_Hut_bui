# Rà soát rủi ro — trạng thái ngày 02/11/2026

> Cập nhật autonomy-v4: bắt buộc hoàn thành quay sau lùi trước khi tiến; quay bình thường tối thiểu800ms, vẫn ngắt ngay vì nguy hiểm. 30 lượt kiểm tra đạt và build thành công. Xem [đặc tả hiện hành](spec.md). Các mô tả v2 bên dưới là lịch sử.

> Hiện hành: autonomy-v2 đã thêm lùi trước quay, chờ đường không RESET và retry sonar. 28 lượt kiểm thử đạt, clean build thành công. Các quy tắc/đếm lượt trong hồ sơ phía dưới thuộc các lần trước; xem [thiết kế mới](autonomy_design.md) và [kiểm chứng hiện hành](validation_current.md). Rủi ro vùng sau, IR kẹt LOW, điểm mù sonar, nguồn/mô-men và độ trễ vật lý chưa được loại bỏ.

## Trạng thái hiện tại

| Hạng mục | Tiến độ |
|---|---|
| R2/R3: bỏ sót sát bên khi quay/lùi | Đã sửa, có kiểm thử hồi quy |
| Hai lỗi thời gian: quá hạn đoạn, nhận lệnh cũ lúc STOP | Đã sửa; main truyền thời điểm tạo và thời hạn đoạn tới SafetyRuntime |
| R4: phụ thuộc thực thi phần mềm | Đã thêm timer ngoài loop, bảo vệ tuổi lệnh và thời hạn đoạn; còn rủi ro CPU/bộ lập lịch treo và độ trễ thực chưa đo |
| R1/R5/R6/R7/R8 | Còn giới hạn vùng cảm biến hoặc cần thử phần cứng; chưa được đóng |

Chạy lại ngày 02/11/2026: 12 nhóm và 10 kịch bản bổ sung, tổng 22 lượt đều đạt. Xem [kiểm tra hiện hành](validation_current.md) và [tiến độ](project_status.md). Chưa nghiệm thu bản này trên robot.

## Hồ sơ rà soát ban đầu ngày 31/10/2026

Các mô tả lỗi, số dòng và kết quả dưới đây thuộc thời điểm ghi nhận; không dùng chúng để kết luận lỗi đã sửa vẫn đang tồn tại. Các mục cập nhật ghi lại việc khắc phục.

Phạm vi: source hiện tại, tài liệu, 11 nhóm host tests và mô phỏng bổ sung. Không có robot thật để đo chuyển động, dòng điện hay độ trễ. Lượt rà soát này không sửa logic vận hành.

> **Cập nhật sau sửa ngày 31/10/2026:** R2/R3 đã được sửa trong source. Mẫu hợp lệ bất kỳ bên nào ≤15 cm ngắt mọi chuyển động; giữ dừng đến khi cả hai bên >18 cm, dừng đủ 200 ms và có bộ đo mới. Không tự quay/lùi lại khi vẫn sát bên; khóa này được giữ qua phục hồi sonar. 12 nhóm test và 9 kịch bản bổ sung đã đạt. Mô tả/tái hiện ban đầu dưới đây được giữ để truy vết, không phải hành vi hiện tại của R2/R3. R1/R4/R5/R6/R7/R8 vẫn còn giới hạn phần cứng hoặc cần đo thực tế. Xem [kết quả bản sửa](validation_side_guard.md).

## Kết luận

Chưa đủ căn cứ cho robot chạy tự chủ không giám sát, đặc biệt gần cầu thang. Các khóa IR, lỗi sonar, giới hạn lùi/quay và chờ đo mới có ích nhưng không bảo vệ toàn thân hoặc vùng sau. Có hai tình huống thiếu giám sát khoảng cách bên đã tái hiện bằng chính BootDrive/RangeBank.

## Rủi ro theo ưu tiên

### R1 — Cao: lùi trong vùng không được quan sát

Mặc định BootDrive bật lùi (`include/boot_drive.hpp`); ba sonar đều phía trước/hai bên trước, chỉ một IR. `src/boot_drive.cpp:21` chấp nhận lùi khi đủ dữ liệu phía trước và còn ngân sách, không có điều kiện phía sau. Hai đoạn ngắn vẫn có thể chạm vật hoặc lùi ra mép sàn phía sau. Thời gian không đại diện cho quãng đường đã đo.

Khắc phục: bổ sung cảm biến khoảng cách và chống rơi phía sau; trước đó chỉ cho lùi trong khu vực kiểm soát hoặc dùng tùy chọn tắt lùi. Không tuyên bố an toàn phía sau bằng cách chỉ giảm thời gian.

### R2 — Đã sửa phần mềm: quay không phản ứng với khoảng cách nguy hiểm bên đối diện

`src/boot_drive.cpp:94` chỉ dừng vì khoảng cách bên đang quay. Tái hiện: bắt đầu quay trái với L=50/C=20/R=20; cập nhật mẫu phải hợp lệ R=3 cm sau 10 ms. Kết quả vẫn TurnLeft. Khi quay tại chỗ, nhiều phần thân cùng quét không gian; số đo cực gần bên còn lại chưa được dùng để dừng, có nguy cơ cọ/kẹp thân. Chưa có mô hình hình học để kết luận vật ở bên đối diện luôn vô hại.

Khắc phục: điều kiện dừng khẩn cho cả hai bên khi quay, sau đó dừng/đo lại. Hiệu chỉnh theo vị trí cảm biến và vùng thân quét; kiểm tra đối xứng quay phải/L gần.

### R3 — Đã sửa phần mềm: lùi không phản ứng với khoảng cách nguy hiểm hai bên

`src/boot_drive.cpp:71` chỉ xét thời hạn và khoảng hở phía trước để kết thúc lùi, ngoài các lỗi chung. Tái hiện: lùi từ C=10 cm; sau 10 ms ghi mẫu trái hợp lệ L=3 cm. Kết quả vẫn Reverse. Tình huống này có thể cọ vật trong lối hẹp hoặc khi hai bánh không đồng tốc; khoảng cách hợp lệ rất gần không làm sonar trở thành lỗi.

Khắc phục: thêm giám sát sát bên lúc lùi và trạng thái dừng đánh giá lại; tránh chuyển ngay thành một vòng lùi mới vì điều kiện sát bên vẫn còn. Bổ sung kiểm tra cả trái/phải và giới hạn thoát kẹt tổng.

### R4 — Cao: thời hạn dừng phụ thuộc vòng lặp tiếp tục chạy

**Cập nhật sau sửa.** Bộ hẹn giờ ESP32 chạy ngoài vòng điều khiển, kiểm tra mỗi 5 ms và yêu cầu STOP khi lệnh motor đã 50 ms chưa được cập nhật. Test mô phỏng đã xác nhận dừng cả hai motor và giữ lỗi khi vòng lặp quay lại. Nếu toàn bộ CPU hoặc tác vụ hẹn giờ bị kẹt, vẫn cần đường ngắt motor độc lập. Mốc dừng cơ khí và độ trễ thực trên robot chưa được đo. Đoạn dưới ghi lại tình trạng trước sửa.

`src/main.cpp` đọc IR và gọi điều khiển trong loop; `src/safety_runtime.cpp:37` giữ lệnh motor đến lần cập nhật tiếp theo. Nếu vòng lặp kẹt/trễ, mốc lùi 198 ms hay quay 1 giây không tự cắt GPIO đúng hạn. Dự án chưa cấu hình đường cắt motor độc lập hoặc EN fail-safe; watchdog mặc định của nền tảng nếu có không chứng minh được giới hạn này.

Khắc phục: nút ngắt nguồn motor vật lý, đường EN mặc định tắt khi khởi động/lỗi, và cơ chế giám sát thời hạn phù hợp. Watchdog/reset chỉ là lớp bổ sung; phải đo thời gian motor thật ngừng. RESET hiện khởi động lại rồi tự chạy sau 5 giây, không phải nút giữ dừng.

### R5 — Cao, cần đo thật: ngưỡng dừng và vùng thân quét chưa nghiệm thu

Motor hiện chỉ điều khiển chiều, không có PWM/encoder. Lùi theo thời gian và quay tối đa 1 giây không bảo đảm quãng lùi/góc quay. Ba sonar được kích tuần tự cách nhau 65 ms, nên mỗi kênh được cập nhật khoảng 195 ms trong vận hành bình thường; code cho phép mẫu hợp lệ tới 500 ms. Quãng đi trong độ trễ này cộng quãng phanh chưa được đo cho bản mới. Khoảng cách hai bên chéo 45° cũng không biểu diễn khoảng hở toàn thân 40×30 cm.

Khắc phục: đo tốc độ/quãng dừng ở nguồn, tải, sàn bất lợi; hiệu chỉnh ngưỡng và giảm tốc khi tiếp cận. Thử vùng quét thân khi quay, không chỉ mặt cảm biến. Không tăng tốc hoặc kéo dài lùi trước khi có số đo.

### R6 — Cao nếu gần mép sàn: IR không tự kiểm tra được mọi kiểu hỏng

GPIO16 INPUT_PULLUP phát hiện HIGH/mất tín hiệu theo cấu hình, nhưng nếu OUT chập GND hoặc cảm biến kẹt LOW, `include/safety_interlock.hpp` luôn coi là không có lỗi IR. Một IR cũng không quan sát được mọi vị trí bánh và đuôi khi xoay/lùi. Đây là giới hạn đã được nêu trong đặc tả, không phải bằng chứng phần cứng đang hỏng.

Khắc phục: chống rơi nhiều vị trí, kiểm tra cảm biến trước chạy và đường ngắt độc lập. Không dùng cầu thang/mép bàn để thử trực tiếp.

### R7 — Vừa: dừng lỗi trong phòng rộng hoặc bề mặt khó phản xạ

HC-SR04 có dải danh định 2–400 cm và góc khoảng 15°; tài liệu yêu cầu điều kiện vật thử phù hợp. Vật nhỏ hoặc ngoài chùm tia không được bảo đảm phát hiện. Khi không có echo hợp lệ, code dừng và nếu không phục hồi trong 2 giây thì giữ lỗi; trong phòng rộng điều này có thể xảy ra dù không có vật cản gần. Không được khắc phục bằng cách coi mọi timeout là đường trống. [Datasheet HC-SR04](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf).

Khắc phục: thử các vật thấp/nhỏ/bề mặt thực tế, thêm bumper hoặc cảm biến bổ sung; phân biệt tình huống ngoài tầm với lỗi điện bằng nguồn thông tin độc lập nếu cần cải thiện khả năng đi tiếp.

### R8 — Vừa, chưa đo: nguồn và nhiệt L298N

Không có thông số dòng kẹt bánh, nhiệt module, điện áp pin hoặc phép đo sụt áp trong dự án. Phanh/đảo chiều và quay tại chỗ cần được thử với tải thật. ST công bố giới hạn dòng DC 2 A mỗi kênh và có sụt áp cầu; khả năng dùng thực tế còn phụ thuộc tản nhiệt/module. Không kết luận module hiện quá dòng chỉ từ source. [ST L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf).

Khắc phục: đo dòng khi quay/kẹt, nhiệt và sụt áp; kiểm tra nguồn logic/motor, GND, diode bảo vệ, tản nhiệt và bảo vệ nguồn theo phần cứng thật.

## Bằng chứng kiểm tra

- Chạy lại `python tests/run_tests.py`: tất cả 11 nhóm, gồm 4 kịch bản bổ sung của main/IRQ/GPIO, đạt. Điều này không bao phủ hết rủi ro bên trên.
- Chương trình C++ tạm dùng source `src/boot_drive.cpp` và `src/range_bank.cpp`, biên dịch C++17 với cảnh báo thành lỗi; ghi mẫu hợp lệ 3 cm sau khi bắt đầu chuyển động. Kết quả:

```text
TURN: left turn started=1; new right=3cm; still turning left=1
REVERSE: started=1; new left=3cm; still reversing=1
```

- Chương trình kiểm tra tạm đã được dọn; source điều khiển giữ nguyên trong lượt rà soát.

Sau sửa: R2/R3 đã có bảo vệ bên chung và kiểm tra hồi quy. Ưu tiên tiếp theo: xử lý R1/R4/R6 ở phần cứng hoặc giới hạn môi trường; đo thực tế R5/R8 trước khi tăng mức tự chủ. R7 cần cải thiện độ phủ cảm biến, không bỏ cơ chế dừng khi dữ liệu không đáng tin.

## Rà soát tổng thể bổ sung

Đã đọc lại đường thu sonar, quản lý độ mới/phục hồi, điều hướng, khóa IR, bộ hẹn giờ motor, main và logger. Chạy lại 12 nhóm kiểm tra với 9 kịch bản bổ sung đều đạt. PlatformIO biên dịch thành công, RAM 21.376 byte và Flash 294.853 byte.

Kiểm tra mở rộng dùng chương trình tạm liên kết trực tiếp source hiện tại, đã dọn sau khi chạy.

- Mô phỏng nhánh ESP32 bằng API hẹn giờ giả lập, gọi đúng callback đã đăng ký. 24 tổ hợp gồm 4 chuyển động, 2 mốc đồng hồ và 3 kết quả khởi tạo hẹn giờ. Đạt các kiểm tra gia hạn lệnh, ngưỡng 49.999/50.000 microsecond, tràn đồng hồ, lỗi khởi tạo, giữ lỗi và ưu tiên IR.
- Chuỗi số đo có seed 314159265, 2.000 phiên, tổng 6.000.000 lượt điều khiển, gồm 945.512 lượt ra lệnh chuyển động. Các điều kiện kiểm tra về độ mới cảm biến, khoảng cách bên, ngưỡng trước, ngân sách tránh và giữ lỗi đều đạt.
- Các mô phỏng này chưa đo lịch thực thi FreeRTOS, thời gian callback thực, cạnh tranh đa lõi hay chuyển động cơ khí.

### Hai lỗi thời gian ghi nhận trước bản sửa — hiện đã khắc phục

1. Bộ giám sát chỉ theo dõi tuổi lần cập nhật lệnh, chưa theo dõi thời hạn tuyệt đối của đoạn chuyển động. Mô phỏng vòng lặp từ mốc lùi 197 ms sang 246 ms vẫn để quyết định lùi kéo dài đến 246 ms. Khoảng trễ 49 ms nhỏ hơn ngưỡng giám sát 50 ms. Cần truyền thời hạn từng đoạn tới bộ giám sát.
2. Khi đang STOP, bộ giám sát không kiểm tra tuổi lệnh mới được đưa xuống. Tái hiện ở SafetyRuntime bằng giữ lệnh Forward một giây rồi áp dụng, kết quả vẫn Forward. Nếu vòng lặp bị trễ giữa khâu tạo lệnh và áp lệnh, quyết định cũ có thể bật motor. Cần mang thời điểm tạo lệnh qua giao diện điều khiển và từ chối lệnh quá hạn.

Tại thời điểm rà soát trước bản sửa, hai lỗi này còn tồn tại; hiện đã được khắc phục như mục tiếp theo. Chưa phát hiện thêm lỗi vi phạm các điều kiện đã kiểm tra trong chuỗi số đo mở rộng. Việc kiểm tra đạt chưa xác nhận được mọi trạng thái có thể xảy ra trên phần cứng.

## Đã sửa hai lỗi thời gian ngày 01/11/2026

main truyền thời điểm tạo lệnh và deadline đoạn tới SafetyRuntime. Lệnh chuyển động cũ từ 50 ms bị từ chối và giữ CONTROL_TIMEOUT. Bộ giám sát dừng theo deadline cố định, giữ STOP/SETTLING đến khi bộ điều khiển xác nhận dừng; cập nhật cùng đoạn không kéo dài deadline.

22 lượt kiểm tra đều đạt, gồm lệnh trễ một giây tại main, xác nhận không có xung HIGH tới motor, không khởi động lại sau lỗi, deadline dừng dù lệnh vừa được cập nhật, chặn gia hạn deadline, tràn đồng hồ, và chuyển động mới sau xác nhận dừng. Firmware ESP32-S3 biên dịch thành công, RAM 21.376 byte, Flash 295.109 byte.

Hai lỗi đã báo ở phần rà soát trước được khắc phục trong source hiện tại. Chưa nạp hoặc chạy robot thật. Bảo vệ timer còn phụ thuộc tác vụ hẹn giờ được thực thi, chưa xác nhận thời hạn vật lý khi CPU/bộ lập lịch treo.

## Bổ sung sửa quay ngày 02/11/2026

Đã tái hiện một mẫu giữa báo trống làm ngắt quay sau 11 ms; thay bằng hai mẫu mới liên tiếp xác nhận đường trống. 26 lượt kiểm thử đạt và build mới thành công. Xem [phân tích luồng quay](turn_flow_review.md). Còn cần thử robot thật, đặc biệt độ trễ xác nhận thêm một chu kỳ sonar và khả năng quay qua hướng trống. Các kết quả 22/24 lượt phía trên là lịch sử trước bổ sung kiểm thử mới.
