# Đặc tả triển khai robot hút bụi ESP32-S3 — Giai đoạn 1

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

> Cập nhật 31/10/2026: theo yêu cầu tự lùi/thoát vật cản mới, hành vi đang triển khai được mô tả trong [README hiện hành](../README.md) và [nghiên cứu bổ sung](research_obstacle_avoidance.md). Các mục dưới đây là đặc tả lịch sử 1.3; quy tắc C≤10 cm giữ lỗi, NO_ESCAPE và đoạn quay 150 ms đã được thay thế trong cấu hình mặc định. Bản hiện tại lùi khi C≤18 cm hoặc không đủ hướng quay, tối đa hai đoạn với mục tiêu 200 ms/đoạn (phát STOP từ 198 ms), dừng ổn định 200 ms/đo mới; quay tối đa 1 giây và dừng sớm khi có đường. Chưa nghiệm thu trên phần cứng.

> Bổ sung bảo vệ sát bên: mọi chuyển động bị ngắt khi một bên ≤15 cm. Giữ `SIDE_BLOCKED` cho đến khi cả hai bên >18 cm, đủ thời gian dừng 200 ms và bộ đo mới sau ổn định. Không lùi/quay cứu kẹt khi khóa bên đang giữ; phục hồi sonar không xóa khóa này, IR vẫn ưu tiên cao nhất. Áp dụng cả cấu hình tắt tự lùi.

Ngày: 13/10/2026. Phiên bản: 1.3. Trạng thái: đặc tả tổng hợp từ thiết kế Q1–Q17 đã được người dùng xác nhận.

**Bổ sung đã duyệt ngày 13/10/2026:** M4 dùng RESET vật lý thay cho lệnh dừng qua ký tự. RESET khởi động lại, không giữ dừng thủ công; firmware đưa bánh dừng khi khởi tạo, chu kỳ 5 giây và tự chạy khi đủ điều kiện vẫn thuộc thiết kế tổng thể. M6 dùng GPIO16 INPUT_PULLUP: HIGH = không thấy sàn hoặc mất tín hiệu IR; không phân biệt chắc chắn hai nguyên nhân, không bảo đảm phát hiện OUT chập GND/cảm biến luôn LOW. Không xem RESET là nút dừng khẩn trong khoảng trước khởi tạo GPIO.

**Bổ sung CV02 đã duyệt ngày 14/10/2026:**

- M1: thu ECHO bằng ngắt GPIO, chỉ ghi thời điểm/cờ; xử lý kết quả trong vòng điều khiển. Phát lần lượt cách nhau ít nhất 65ms.
- M2: thời hạn toàn bộ phép đo 30ms từ TRIG đến đủ xung ECHO. Hết hạn không đủ xung là không xác định.
- M3: hợp lệ khi cạnh lên rồi xuống đúng thứ tự, 2–400cm, hoàn tất trong 30ms. Không có cạnh lên: NO_RISE; chưa có cạnh xuống: NO_FALL; HIGH trước TRIG: BUSY, không kích trong lượt đó; ngoài phạm vi: OUT_OF_RANGE. Cạnh không thuộc phép đo đang hoạt động bỏ qua. Xung sai thứ tự: MALFORMED. Mẫu lỗi ngắt chuỗi phục hồi. Kết quả đến muộn sau timeout không được phục hồi hoặc gán sang lượt kế.
- M5: log tổng hợp mỗi 500ms và ghi nhận thay đổi trạng thái/lỗi; không chặn IR. Dữ liệu không hợp lệ hiện ? cùng nguyên nhân, không dùng số đo cũ như số mới.
- CV01: người dùng xác nhận đã qua test IR đứng yên, đủ tiếp tục CV02. Ngắt bánh thật đang chạy chưa được nghiệm thu.

**Hiệu chỉnh được người dùng duyệt ngày 15/10/2026:**

- Ngưỡng phát STOP khi đang tiến: phía trước ≤30cm, thay cho25cm. Cho tiến lại vẫn ≥35cm; hai bên vẫn >15cm; C≤10cm vẫn giữ lỗi đến RESET. Các ngưỡng chọn bên quay/giới hạn quay và thời gian khác giữ nguyên.
- Mục tiêu hiệu chỉnh phần cứng: khi chạy tới vật phẳng đứng yên trong bài test, robot đứng hẳn cách vật ít nhất15cm, đo từ mặt cảm biến giữa; thân không chạm vật. 30cm là ngưỡng thử đã duyệt, không phải bảo đảm đạt15cm cho mọi điều kiện. Mỗi lượt ít nhất3lần với cùng nguồn/tải/sàn; bất kỳ lần nào dưới15cm thì chưa đạt và cần chẩn đoán/hiệu chỉnh tiếp.
- Kích thước người dùng xác nhận: thân chữ nhật dài40cm, rộng30cm; từ tâm trục bánh tới đầu27cm, đuôi13cm; mặt cảm biến giữa ở phía trước tâm27cm. Hai cảm biến bên nghiêng khoảng45°. Người dùng đã quay thủ công không chạm; không suy diễn quay motor đã nghiệm thu.
- Đã đo5lượt khoảng cách dừng11–18cm từ cảm biến với cấu hình25cm. Đo tĩnh20/43/118cm và kê bánh motor quay: C ổn định theo báo cáo người dùng. Các lần IR=1 do người dùng di chuyển robot, không gán thành lỗi IR chưa rõ nguyên nhân.

**Tính ưu tiên:** tài liệu này thay thế các lựa chọn khác trong code thử trước đó. Những giá trị như tự chạy sau 3 giây, quay 250ms hoặc ngưỡng bên 12cm trong bản thử không còn là yêu cầu. Tài liệu không phải firmware đã triển khai hoặc đã nghiệm thu. Không tạo mã nguồn, issue, PR hoặc đăng lên GitHub trong nhiệm vụ này.

## 1. Problem Statement — Bài toán

Robot cần thực hiện di chuyển cơ bản bằng hai bánh: chạy thẳng, dừng trước vật cản, quay tìm hướng trống và dừng khi cảm biến chống rơi báo mất sàn. Người dùng cần hành vi nhất quán, biết lúc nào robot tự tiếp tục và lúc nào phải xử lý nguyên nhân rồi RESET.

Các bài test riêng đã xác nhận L298N điều khiển đúng chiều hai bánh. Bản chốt thiết kế là nguồn yêu cầu của giai đoạn này; không dùng hành vi ngẫu nhiên hoặc quyết định chưa duyệt trong code thử làm tiêu chuẩn.

## 2. Solution — Giải pháp

Điều khiển bằng máy trạng thái. Sau RESET, robot giữ bánh dừng và kiểm tra cảm biến ít nhất 5 giây. Khi đủ dữ liệu, robot đánh giá đường phía trước: tiến nếu đủ khoảng trống hoặc chọn hướng tránh nếu đang bị chặn. Robot quay từng đoạn 150ms, dừng ổn định 200ms, lấy bộ đo mới rồi quyết định tiếp.

RESET vật lý khởi động lại ESP32; trong khi firmware hoạt động, chống rơi có thể ngắt hành động. Mất độ tin cậy siêu âm làm robot dừng kiểm tra; chỉ được tự phục hồi theo điều kiện quy định. Các lỗi giữ dừng chỉ được xóa bằng RESET sau khi người dùng xử lý nguyên nhân.

## 3. User Stories — Nhu cầu sử dụng

1. Là người vận hành, tôi muốn robot đứng yên ít nhất 5 giây sau RESET để có thời gian kiểm tra trạng thái trước khi robot tự hoạt động.
2. Là người vận hành, tôi muốn robot chỉ tự chuyển động khi cảm biến đủ điều kiện để không chạy chỉ vì đã hết thời gian chờ.
3. Là người vận hành, tôi muốn robot tiến khi đường đủ trống để thử di chuyển cơ bản.
4. Là người vận hành, tôi muốn robot dừng trước khi thân chạm vật cản để tránh va chạm trong vùng quan sát.
5. Là người vận hành, tôi muốn robot dừng khi một bên quá sát để không tiếp tục tiến sát vật.
6. Là người vận hành, tôi muốn robot chọn bên đủ khoảng trống và ưu tiên bên rộng hơn để tránh vật cản.
7. Là người vận hành, tôi muốn robot xử lý hai bên gần bằng nhau theo quy tắc cố định để có thể kiểm tra kết quả.
8. Là người vận hành, tôi muốn robot giữ hướng tránh nếu hướng đó vẫn đủ trống để không đổi trái–phải liên tục.
9. Là người vận hành, tôi muốn robot quay ngắn rồi dừng đo lại để quyết định bằng dữ liệu mới.
10. Là người vận hành, tôi muốn robot tự chạy tiếp sau một lần tránh bình thường để không phải RESET mỗi lần dừng.
11. Là người vận hành, tôi muốn robot không tự lùi vì chưa có cảm biến kiểm tra phía sau.
12. Là người vận hành, tôi muốn tín hiệu chống rơi dừng được cả tiến lẫn quay.
13. Là người vận hành, tôi muốn robot giữ lỗi chống rơi dù IR trở về 0 để việc tiếp tục chạy cần sự can thiệp của tôi.
14. Là người vận hành, tôi muốn timeout siêu âm được coi là chưa xác định để không bị diễn giải thành đường trống.
15. Là người vận hành, tôi muốn lỗi siêu âm tạm thời được tự phục hồi khi có đủ mẫu hợp lệ để giảm thao tác RESET không cần thiết.
16. Là người vận hành, tôi muốn robot dừng giữ lỗi khi cảm biến không phục hồi đúng hạn.
17. Là người vận hành, tôi muốn robot không cố quay khi hai bên đều không đủ khoảng trống.
18. Là người vận hành, tôi muốn số đoạn quay bị giới hạn để robot không tìm đường vô tận.
19. Là người vận hành, tôi muốn nhấn RESET để bắt đầu lượt mới, firmware đưa bánh về dừng khi khởi tạo và kiểm tra 5 giây trước khi tự hoạt động nếu đủ điều kiện.
20. Là người vận hành, tôi muốn quan sát khoảng cách, trạng thái và nguyên nhân dừng để đối chiếu với bảng nghiệm thu.
21. Là người triển khai, tôi muốn kiểm tra cả ranh giới bằng và gần ngưỡng để hành vi không phụ thuộc cách viết điều kiện.

## 4. Implementation Decisions — Quyết định triển khai

### 4.1. Phần cứng và thuật ngữ

| Thiết bị | Kết nối đã chốt | Vai trò |
|---|---|---|
| L298N bánh trái | OUT1–OUT2; IN1=GPIO4, IN2=GPIO5 | Điều khiển bánh trái |
| L298N bánh phải | OUT3–OUT4; IN3=GPIO6, IN4=GPIO7 | Điều khiển bánh phải |
| HC-SR04 trái | TRIG=GPIO10, ECHO=GPIO8 qua chia áp | Khoảng cách bên trái |
| HC-SR04 giữa | TRIG=GPIO11, ECHO=GPIO13 qua chia áp | Khoảng cách phía trước |
| HC-SR04 phải | TRIG=GPIO12, ECHO=GPIO15 qua chia áp | Khoảng cách bên phải |
| IR LM393 | OUT=GPIO16; 0=thấy sàn, 1=không thấy sàn | Chống rơi tại vùng dò |

Giữ cấu hình nguồn và chiều quay đã hoạt động ở bài test L298N; giữ jumper ENA/ENB. Mỗi ECHO có cầu chia áp riêng: ECHO qua 10kΩ tới điểm GPIO, điểm đó qua 20kΩ xuống GND. Các thiết bị dùng GND chung. IR dùng mức tín hiệu phù hợp 3.3V như bài test đã hướng dẫn.

- **Dừng tạm:** bánh dừng để đánh giá, ổn định hoặc phục hồi cảm biến; có thể tự tiếp tục theo điều kiện.
- **Giữ lỗi:** bánh dừng và không tự hoạt động lại; RESET mới bắt đầu một chu kỳ mới.
- **Một lần tránh:** chuỗi các đoạn quay và đánh giá kể từ khi cần tránh; có thể bao gồm các đoạn tiến ngắn chưa đủ 2 giây để xóa bộ đếm.
- **Khoảng cách:** đo từ mặt cảm biến, không phải khoảng hở từ mép thân robot.
- **Dữ liệu mới sau dừng:** phép đo được kích sau mốc ổn định/đánh giá yêu cầu; không dùng mẫu đang đo lúc robot còn quay để cho phép chạy lại.

### 4.2. Phạm vi chuyển động và thứ tự ưu tiên

Chỉ có ba lệnh chuyển động cấp cao: tiến, dừng và quay tại chỗ trái/phải. Quay tại chỗ có thể làm hai bánh quay ngược chiều nhau; điều này không phải chế độ lùi toàn robot.

| Ưu tiên | Điều kiện | Quy tắc |
|---|---|---|
| Ngoài luồng phần mềm | RESET vật lý | Khởi động lại; đưa bánh dừng khi khởi tạo, không phải giữ dừng thủ công |
| 1 | IR=1 | Dừng ngay lần đọc HIGH đầu tiên, giữ đến RESET |
| 2 | Siêu âm timeout, dữ liệu không hợp lệ hoặc quá cũ | Cấm chuyển động; dừng kiểm tra lại |
| 3 | Vật cản quá gần hoặc đạt ngưỡng dừng | Dừng trước khi chọn hướng; ≤10cm phía trước là giữ lỗi |
| 4 | Đủ điều kiện di chuyển | Thực hiện hành vi của trạng thái |

Nhiều điều kiện đồng thời không được tạo bất kỳ lệnh chuyển động nào. Không xóa lỗi chống rơi đã ghi nhận chỉ vì một lỗi cảm biến khác đang được xử lý. Khi đã giữ lỗi, dữ liệu trở lại bình thường không tự xóa lỗi. Không có lệnh dừng/running qua ký tự. RESET là cơ chế khởi động lượt mới, không thêm API xóa giữ lỗi để chạy lại trong cùng lượt.

### 4.3. Tham số và ranh giới

| Tham số | Giá trị | Ý nghĩa |
|---|---:|---|
| Kiểm tra sau RESET | 5 giây | Không chuyển động trước khi hết mốc này |
| Dừng tiến phía trước | ≤30cm | Dừng và đánh giá hướng tránh |
| Cho phép tiến từ trạng thái đứng yên | ≥35cm phía trước | Đồng thời cả hai bên phải >15cm |
| Chọn bên quay | ≥30cm | Chỉ bên đáp ứng mới được chọn |
| Dừng tiến khi một bên quá sát | ≤15cm | Dừng và đánh giá lại |
| Dừng quay khi bên đang quay quá sát | ≤15cm | Ngắt đoạn quay, ổn định rồi đánh giá lại |
| Giữ lỗi phía trước quá gần | ≤10cm | Người dùng xử lý rồi RESET |
| Hai bên gần bằng nhau | Chênh lệch tuyệt đối ≤5cm | Lần đầu ưu tiên trái nếu cả hai đủ trống |
| Một đoạn quay | 150ms | Kết thúc sớm nếu điều kiện dừng xuất hiện |
| Ổn định sau quay | 200ms | Sau đó bắt đầu lấy bộ đo mới |
| Giới hạn quay | 8 đoạn/lần tránh | Chỉ giữ lỗi nếu sau đoạn 8 vẫn không có đường |
| Xóa bộ đếm tránh | 2 giây tiến liên tục | Không xóa chỉ vì vừa cho lệnh tiến |
| Khoảng cách thời điểm phát siêu âm | Ít nhất 65ms | Phát lần lượt, không phát đồng thời |
| Tuổi dữ liệu | >500ms là quá cũ | Đúng 500ms chưa vượt giới hạn |
| Cửa sổ phục hồi siêu âm | 2 giây | Không gia hạn liên tục do timeout mới |
| Xác nhận phục hồi | 3 mẫu hợp lệ liên tiếp/cảm biến | Mỗi cảm biến phải đạt điều kiện trong cửa sổ phục hồi |

Khi đang tiến: phía trước >30cm và hai bên >15cm thì được tiếp tục. Khi đang đứng yên, kể cả sau RESET: phía trước <35cm thì chưa cho tiến, phải đánh giá hướng tránh. Đúng 30cm thì dừng; đúng 35cm đáp ứng điều kiện phía trước; đúng 15cm không đủ điều kiện tiến; đúng 30cm đủ điều kiện chọn bên quay.

### 4.4. Máy trạng thái

| Trạng thái | Lệnh bánh | Hành vi và chuyển trạng thái |
|---|---|---|
| KHỞI_ĐỘNG | Dừng | Đọc cảm biến trong ít nhất 5 giây. IR vẫn được ưu tiên. Hết 5 giây, dữ liệu đủ thì ĐÁNH_GIÁ; chưa đủ thì PHỤC_HỒI_CẢM_BIẾN. |
| ĐÁNH_GIÁ | Dừng | Chờ bộ dữ liệu mới, hợp lệ. Phía trước ≤10cm: GIỮ_LỖI. Đủ điều kiện tiến: CHẠY_THẲNG. Nếu chưa đủ thì chọn hướng theo 4.5. Không bên nào đủ: GIỮ_LỖI. Nếu cần quay mà đã hết 8 đoạn: GIỮ_LỖI. |
| CHẠY_THẲNG | Hai bánh tiến | Giữ chạy nếu trước >30cm và hai bên >15cm. Đạt ngưỡng dừng: dừng rồi ĐÁNH_GIÁ. Phía trước ≤10cm: GIỮ_LỖI. Dữ liệu hỏng/cũ: PHỤC_HỒI_CẢM_BIẾN. |
| QUAY_TRÁI / QUAY_PHẢI | Hai bánh ngược chiều theo hướng đã kiểm chứng | Quay tối đa 150ms. Bên đang quay ≤15cm hoặc hết thời gian: dừng và ỔN_ĐỊNH. Phía trước ≤10cm: GIỮ_LỖI. Mất dữ liệu: dừng và PHỤC_HỒI_CẢM_BIẾN; không hoàn thành phần quay còn lại. |
| ỔN_ĐỊNH | Dừng | Chờ ít nhất 200ms từ lúc ngừng quay; tiếp tục giám sát ưu tiên. Lấy bộ đo mới sau mốc này rồi ĐÁNH_GIÁ. |
| PHỤC_HỒI_CẢM_BIẾN | Dừng | Đo lại tối đa 2 giây. Đủ 3 mẫu hợp lệ liên tiếp trên mỗi cảm biến và không có mẫu quá cũ: chuyển ĐÁNH_GIÁ, không quay lại ngay hành động dang dở. Không phục hồi đúng hạn: GIỮ_LỖI. |
| GIỮ_LỖI | Dừng | Ghi nhận nguyên nhân, tiếp tục quan sát nhưng không tự chạy lại. RESET xóa trạng thái và bắt đầu KHỞI_ĐỘNG 5 giây. |

Sau RESET, việc siêu âm đang khởi tạo chưa có mẫu không làm robot chuyển động hoặc giữ lỗi ngay do chưa đủ dữ liệu. Nếu đến mốc 5 giây vẫn chưa đủ dữ liệu, bắt đầu cửa sổ phục hồi 2 giây. IR=1 vẫn gây giữ lỗi ngay, kể cả trong giai đoạn kiểm tra đầu.

### 4.5. Quyết định hướng tránh và bộ đếm

1. Dừng và lấy dữ liệu mới trước khi quyết định.
2. Nếu đủ điều kiện tiến, tiến; không quay chỉ để dùng hết bộ đếm.
3. Bên <30cm không được chọn để bắt đầu đoạn quay.
4. Nếu hướng đã chọn vẫn ≥30cm, giữ hướng đó.
5. Nếu hướng cũ không đủ, chọn lại trong các bên đủ điều kiện.
6. Chỉ trái đủ thì chọn trái; chỉ phải đủ thì chọn phải.
7. Cả hai đủ: chênh lệch ≤5cm thì ưu tiên trái nếu chưa có hướng giữ; chênh lệch >5cm thì chọn bên rộng hơn.
8. Không bên nào đủ: giữ lỗi, không tự lùi hoặc cố quay.
9. Mỗi đoạn quay bắt đầu tính một lượt, kể cả nếu bị ngắt sớm. Dừng đo hoặc phục hồi cảm biến không tự xóa số lượt đã dùng.
10. Sau đoạn thứ 8, vẫn được kiểm tra để cho tiến nếu đường đã đủ trống; chỉ cấm bắt đầu đoạn thứ 9 khi chưa có đường.
11. Xóa bộ đếm và hướng giữ sau 2 giây CHẠY_THẲNG liên tục. Nếu dừng trước mốc đó thì lần tránh cũ chưa được xóa.

### 4.6. Dữ liệu, phục hồi và thông tin quan sát

Mỗi siêu âm cung cấp khoảng cách nếu hợp lệ, cờ hợp lệ, thời điểm kích/thu và số mẫu hợp lệ liên tiếp. Không biến timeout thành 0cm hoặc khoảng cách vô hạn. Mẫu rất gần phải gây dừng theo ngưỡng mà không chờ đủ ba mẫu hoặc lọc trung vị.

Trong phục hồi, chuỗi ba mẫu phải được tích lũy mới trong cửa sổ phục hồi; mẫu lỗi ngắt chuỗi của cảm biến tương ứng. Không dùng chuỗi cũ trước lỗi để cho chạy lại. Ba cảm biến không cần hoàn thành cùng một thời điểm, nhưng tại lúc phục hồi mỗi cảm biến đều phải đạt chuỗi và tuổi mẫu còn cho phép.

Trước khi cho chuyển động từ đứng yên cần đủ dữ liệu hợp lệ ổn định; dùng điều kiện ba mẫu liên tiếp trên mỗi cảm biến để nhất quán với xác nhận phục hồi đã chốt. Sau quay, ít nhất bộ mẫu dùng quyết định phải được kích sau thời gian ổn định. Không bắt buộc lấy lại ba mẫu ở mỗi lần đánh giá nếu không xảy ra lỗi dữ liệu.

Thông tin quan sát phục vụ kiểm tra gồm: trạng thái, khoảng cách hoặc dấu không xác định của ba siêu âm, IR, hướng tránh, số lượt quay và nguyên nhân dừng. Các nguyên nhân giữ lỗi phải phân biệt được: chống rơi hoặc mất tín hiệu IR, phía trước quá gần, không có hướng tránh, siêu âm không phục hồi, hết giới hạn tránh.

### 4.7. Tổ chức triển khai đề xuất

Các trách nhiệm gồm thu nhận cảm biến, quyết định trạng thái/ưu tiên, xuất lệnh bánh và thông tin quan sát. Đây là đề xuất phân chia trách nhiệm, không bắt buộc số lượng module hoặc cấu trúc tệp.

Tách việc nhận dữ liệu cảm biến và thời gian khỏi quyết định hành vi để có thể kiểm tra cùng logic bằng đầu vào mô phỏng. Lệnh bánh không được do nhiều nhánh độc lập ghi đè nhau: quyết định cuối cùng phải tuân theo ưu tiên. Không dùng chờ dài khiến IR không được xử lý khi đang tiến/quay/chờ đo. Cách bắt xung ECHO cụ thể được chọn ở bước triển khai; đặc tả không bắt buộc dùng cách polling của bản thử.

## 5. Testing Decisions — Quyết định kiểm tra

### 5.1. Ranh giới kiểm tra

Ưu tiên một ranh giới hành vi: đầu vào cảm biến có dấu thời gian, thời gian mô phỏng, RESET → lệnh bánh, trạng thái và nguyên nhân dừng quan sát được. Kiểm tra hành vi ở ranh giới này thay vì tên hàm, số module hay cấu trúc code.

Đây là phương án kiểm tra đề xuất để hiện thực đặc tả, chưa phải hạ tầng test đã có. Không có repo, glossary hoặc ADR được cung cấp trong nhiệm vụ; không khẳng định đã có test tự động tương tự. Các bài test riêng L298N, HC-SR04 và IR là cơ sở kiểm tra phần cứng hiện có.

Kiểm tra logic mô phỏng xác nhận ưu tiên, thời gian, mẫu mới/cũ, ranh giới ngưỡng và giới hạn tránh. Kiểm tra trên robot thật xác nhận chiều bánh, khoảng dừng, chuyển động khi quay và đáp ứng IR. Test mô phỏng không chứng minh robot thật dừng trước va chạm hoặc chống rơi toàn thân.

### 5.2. Bảng nghiệm thu hành vi

Mỗi tình huống phải thử ít nhất 3 lần. Ghi lại kết quả từng lần và không đánh dấu đạt nếu có lần sai.

| ID | Tình huống | Kết quả đạt |
|---|---|---|
| T01 | RESET; đường trống, IR=0, dữ liệu đủ | Không chuyển động trước 5 giây; sau mốc đó tự tiến khi đủ điều kiện. |
| T02 | RESET khi IR=1 | Không chuyển động; giữ lỗi chống rơi. IR về 0 không tự xóa lỗi. |
| T03 | RESET; phía trước bị chặn nhưng >10cm, có bên ≥30cm | Không tiến vào vật; chỉ đánh giá/quay sau 5 giây và đủ dữ liệu. |
| T04 | Đang tiến, đưa vật tới ngưỡng dừng phía trước | Ra lệnh dừng tại ≤30cm; robot thật đứng hẳn cách vật ≥15cm từ mặt cảm biến giữa trong bài hiệu chỉnh, thân không chạm vật. |
| T05 | Đang tiến, một bên ≤15cm | Dừng và đánh giá lại; không tiếp tục tiến. |
| T06 | Trước bị chặn; chỉ trái ≥30cm | Chọn quay trái. |
| T07 | Trước bị chặn; chỉ phải ≥30cm | Chọn quay phải. |
| T08 | Cả hai bên đủ; chênh lệch ≤5cm; chưa chọn hướng | Chọn trái. |
| T09 | Cả hai bên đủ; chênh lệch >5cm; chưa chọn hướng | Chọn bên rộng hơn. |
| T10 | Đã chọn hướng; bên đó vẫn ≥30cm nhưng bên kia rộng hơn | Giữ hướng trong cùng lần tránh. |
| T11 | Hai bên đều <30cm khi cần tránh | Giữ dừng, báo không có hướng tránh; RESET sau xử lý mới khởi động lại. |
| T12 | Đoạn quay bình thường | Không quay quá 150ms; đứng yên ít nhất 200ms; quyết định bằng bộ đo mới sau ổn định. |
| T13 | Trong lúc quay, bên đang quay ≤15cm | Ngắt quay sớm, dừng ổn định rồi đánh giá lại. |
| T14 | Sau quay, trước ≥35cm và hai bên >15cm | Tự tiến sau khi hoàn tất kiểm tra; không cần RESET. |
| T15 | IR lên 1 khi đang tiến | Dừng tại lần đọc HIGH đầu tiên; giữ lỗi đến RESET. |
| T16 | IR lên 1 khi đang quay | Ngắt quay, không chờ hết 150ms; giữ lỗi đến RESET. |
| T17 | IR lên 1 khi chờ đo/ổn định | Giữ bánh dừng và ghi nhận lỗi ngay; không quay/tiến sau thời gian chờ. |
| T18 | Siêu âm timeout khi chuyển động | Dừng; không coi hướng đó là trống. |
| T19 | Phục hồi siêu âm trong ≤2 giây với đủ ba mẫu liên tiếp/cảm biến | Đánh giá đường lại; không tiếp tục phần quay còn dang dở. |
| T20 | Chỉ một/hai cảm biến phục hồi hoặc chuỗi bị mẫu lỗi ngắt | Chưa cho chuyển động; sau 2 giây không đạt thì giữ lỗi. |
| T21 | Dữ liệu siêu âm >500ms | Không cho phép tiếp tục chuyển động; vào phục hồi. |
| T22 | Sau đoạn quay thứ 8 vẫn chưa đủ đường tiến | Không bắt đầu đoạn 9; giữ lỗi hết giới hạn tránh. |
| T23 | Sau đoạn quay thứ 8 đã đủ điều kiện tiến | Cho phép tiến; không giữ lỗi chỉ vì bộ đếm bằng 8. |
| T24 | Tiến <2 giây rồi lại phải tránh | Giữ số đoạn quay của lần tránh cũ. |
| T25 | Tiến liên tục đủ 2 giây | Xóa bộ đếm và hướng giữ cho lần tránh kế tiếp. |
| T26 | Phía trước ≤10cm | Dừng giữ lỗi; không tự quay hoặc lùi. |
| T27 | Nhấn RESET vật lý ở bất kỳ trạng thái nào | Khởi động lại; firmware đưa bánh dừng khi khởi tạo. Bản hoàn chỉnh đứng yên ít nhất 5 giây rồi xét tự chạy khi đủ điều kiện. Không kiểm tra giữ dừng thủ công hoặc ký tự Serial. |
| T28 | Sau lỗi giữ dừng, nguyên nhân đã hết nhưng chưa RESET | Vẫn đứng yên. RESET bắt đầu lại chu kỳ 5 giây. |
| T29 | Khoảng cách dao động quanh 30cm sau khi đã dừng | Không tiến lại nếu trước chưa ≥35cm. |
| T30 | IR xuất hiện cùng lỗi siêu âm hoặc vật cản | Không lệnh chuyển động nào được xuất; lỗi chống rơi không bị tự xóa khi siêu âm phục hồi. RESET vật lý khởi động lại, không tham gia phân xử như một lệnh Serial. |
| T31 | Hết 5 giây khởi động, siêu âm chưa đủ điều kiện | Giữ dừng, bắt đầu phục hồi; không gia hạn khởi động rồi tự tiến bằng dữ liệu thiếu. |

### 5.3. Kiểm tra ranh giới và thời gian

- Phía trước: 10cm, ngay trên 10cm; 30cm, ngay trên 30cm; ngay dưới 35cm, 35cm.
- Bên: 15cm, ngay trên 15cm; ngay dưới 30cm, 30cm; chênh lệch 5cm và ngay trên 5cm.
- Khoảng trước 30–35cm: tiếp tục nếu đang tiến và chưa đạt ngưỡng dừng; không bắt đầu tiến nếu đang đứng yên và chưa đạt 35cm.
- Thời gian: trước/đúng/sau 5 giây; không vượt 150ms quay; không quyết định bằng mẫu trước mốc ổn định 200ms; tuổi mẫu 500ms và >500ms; xóa bộ đếm trước/đúng 2 giây.
- Phục hồi: một/hai mẫu chưa đủ; mẫu thứ ba liên tiếp hoàn thành điều kiện; timeout mới không gia hạn cửa sổ. Tại mốc 2 giây, nếu bộ dữ liệu đã hoàn thành điều kiện phục hồi thì được đánh giá lại; nếu chưa đủ thì giữ lỗi.
- Lấy mẫu: các thời điểm phát liên tiếp cách ít nhất 65ms; bộ đo trước/quá trình quay không được thay thế bộ đo sau ổn định để cho tiến.

### 5.4. Thử trên phần cứng và giới hạn chứng minh

Đầu tiên kê bánh khỏi mặt đất để kiểm tra chiều tiến/quay và trạng thái dừng khi khởi tạo; giữ bề mặt dưới IR để trạng thái sàn đúng. Sau đó thử trên sàn phẳng có giám sát, với vật phẳng dễ quan sát bằng siêu âm. Thử chống rơi bằng cách làm mất bề mặt dưới IR khi robot được giữ chắc, chưa để robot tự chạy tới cầu thang.

Nếu robot thật không dừng trước khi thân chạm vật, bài thử không đạt dù logic đã ra lệnh dừng đúng 30cm. Phải hiệu chỉnh ngưỡng theo tốc độ, vị trí cảm biến và quãng dừng rồi ghi lại thay đổi. Các thông số đã chốt là giá trị thử ban đầu, không phải bảo đảm cho mọi kiểu sàn hoặc vật cản.

Không chốt thêm một con số độ trễ chống rơi chưa được đo. Ghi nhận độ trễ ra lệnh dừng và quãng di chuyển còn lại để đánh giá cơ khí. Một IR không chứng minh chống rơi ở mọi góc thân robot; ba siêu âm phía trước không chứng minh phía sau đủ chỗ quay.

## 6. Out of Scope — Ngoài phạm vi

- Viết/nạp firmware, tạo test code hoặc tuyên bố đã build/đã nghiệm thu trong nhiệm vụ lập đặc tả.
- Đăng GitHub, tạo issue hoặc PR, cấu hình tracker.
- Tự lùi, tự cứu khỏi mép, tự quay để thoát lỗi chống rơi.
- Encoder, IMU, giữ hướng chính xác hoặc quay theo góc đo.
- Điều chỉnh PWM hai bánh khi đang giữ jumper ENA/ENB.
- Chạy theo dải, trở lại đường cũ, phân biệt chắc chắn tường với đồ vật, bảo đảm phủ sạch phòng.
- ROS2/SLAM, bản đồ, định vị, quay về dock.
- Điều khiển điện thoại, motor hút/chổi và chức năng lau.
- Phát hiện kẹt bánh thật: giới hạn lượt quay chỉ giới hạn hành vi tìm đường.

## 7. Further Notes — Ghi chú

1. Thiết kế Q1–Q17 đã được xác nhận; nhiệm vụ này tổng hợp, không mở thêm vòng phỏng vấn và không dùng bản thử làm nguồn yêu cầu ưu tiên hơn.
2. Không có mã nguồn dự án hiện hành, glossary hoặc ADR trong workspace được kiểm tra cho nhiệm vụ này. Tài liệu dùng thuật ngữ của phiên chốt; chưa kết luận về kiến trúc hoặc tình trạng test của một repo cụ thể.
3. M1–M6 đã chốt theo các bổ sung phiên bản 1.1/1.2; không còn lựa chọn chặn CV02 ở khoản này. Không mang mặc định khác từ code thử vào tài liệu như quyết định đã duyệt. Bất kỳ chi tiết kỹ thuật nào phải giữ hợp đồng hành vi và không khiến timeout được coi là đường trống.
4. Tại bước triển khai, đối chiếu hướng lắp ba siêu âm, vị trí IR, phần thân nhô trước cảm biến và chiều bánh thực tế. Không coi nhãn trái/phải trong code là chứng cứ hướng lắp đã đúng.
5. Tài liệu không bảo đảm phát hiện mọi vật nhỏ, bề mặt phản xạ kém, mép ở ngoài vùng IR hoặc vật nằm sau robot. Đó là giới hạn vùng quan sát của cấu hình giai đoạn 1.

