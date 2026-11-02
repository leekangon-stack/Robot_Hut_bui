# Nghiên cứu và đề xuất tránh vật cản, tự lùi

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

Ngày nghiên cứu: 31/10/2026. Phạm vi: ESP32-S3, L298N, ba HC-SR04 phía trước/trái/phải và IR chống rơi hiện có trong dự án.

## Kết luận

Nên giữ cách điều khiển phản xạ theo trạng thái: **tiến → dừng → đo lại → lùi ngắn khi quá gần → dừng ổn định → đo lại → chọn bên rộng hơn → quay → tiến tiếp khi đủ khoảng trống**. Mỗi chuyển động cứu kẹt phải có thời hạn và giới hạn số lần. Không cần đưa ROS, SLAM hay bản đồ vào phần cứng hiện tại; tài liệu Nav2 bên dưới chỉ dùng tham khảo nguyên tắc hành vi phục hồi có giới hạn.

Các ngưỡng khoảng cách và thời gian lùi là tham số thử nghiệm của robot này, không phải số liệu do tài liệu linh kiện bảo đảm. Bộ tham số thực tế phải đọc ở mã nguồn/README sau khi tích hợp và được hiệu chỉnh bằng chuyển động thật.

## Căn cứ từ nguồn gốc

### HC-SR04: cần đo tuần tự và phân biệt lỗi với khoảng trống

Datasheet ghi dải đo danh định 2–400 cm, góc đo khoảng 15°, xung kích tối thiểu 10 µs, khoảng cách suy ra từ độ rộng ECHO. Tài liệu đề nghị chu kỳ đo trên 60 ms; yêu cầu vật thử có diện tích đủ lớn và bề mặt tương đối phẳng cũng cho thấy phép đo phụ thuộc vật phản xạ. Giữ khoảng cách kích tuần tự 65 ms của dự án là phù hợp với khuyến nghị chu kỳ; ba mẫu vẫn được thu ở ba thời điểm khác nhau. [Datasheet HC-SR04 do ElecFreaks phát hành, SparkFun lưu trữ, trang 1–3](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf).

Tài liệu Arduino quy định `pulseIn()` trả 0 khi hết thời gian chờ mà chưa nhận xung hoàn chỉnh. Đây là trạng thái đo không thành công, không chứng minh có vật ở 0 cm hay đường trống. Dự án hiện dùng bắt cạnh ECHO riêng; nguyên tắc phân biệt timeout với phép đo hợp lệ vẫn áp dụng. [Arduino: pulseIn](https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/).

**Đề xuất thiết kế:** giữ dữ liệu lỗi/quá cũ là lý do dừng; không đổi timeout thành khoảng cách vô hạn để robot chạy. Mẫu hợp lệ quá gần cần tác động ngay, không chờ lọc trung bình nhiều mẫu. Khi lấy quyết định sau chuyển động, yêu cầu bộ đo mới được kích sau thời gian ổn định.

### L298N: thực hiện được lùi và dừng bằng các ngõ IN hiện có

Theo bảng 5, khi enable HIGH, hai ngõ điều khiển đối mức cho hai chiều motor; hai ngõ bằng nhau cho chế độ dừng nhanh. Khi enable LOW, motor dừng kiểu thả trôi. Do dự án giữ jumper ENA/ENB, đặt IN1–4 LOW tạo lệnh dừng theo chế độ hai ngõ bằng nhau. Datasheet cũng yêu cầu dòng phanh không vượt giới hạn 2 A; cần kiểm tra module và motor thực tế. [STMicroelectronics: L298 datasheet, bảng 5 và phần 5.3](https://www.st.com/resource/en/datasheet/l298.pdf).

**Đề xuất thiết kế:** thêm lệnh `Reverse` với hai bánh cùng lùi theo chiều dây đã xác nhận. Đi qua trạng thái STOP trước đổi từ tiến sang lùi và từ lùi sang quay/tiến, đồng thời có thời gian ổn định cơ khí. Tránh dùng `delay()` dài khiến mất kiểm tra IR hoặc deadline. Không suy ra quãng lùi chính xác từ số mili giây vì chưa có encoder/tốc độ đo được.

### Hành vi lùi phục hồi phải có giới hạn

Nav2 định nghĩa BackUp bằng quãng dịch chuyển, vận tốc, thời gian cho phép; kiểm tra va chạm mặc định được bật. Behavior Server có kiểm tra bằng costmap/footprint và tham số giới hạn gia tốc. Đây là ví dụ nguồn gốc cho việc phục hồi có giới hạn và giám sát va chạm, không phải thuật toán có thể chép nguyên xi sang robot ba sonar. [Nav2 BackUp](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/BackUp/), [Nav2 Behavior Server](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/).

**Đề xuất thiết kế:** lùi theo đoạn ngắn có thời hạn, giới hạn tổng số đoạn trong một lần tránh; dừng sớm khi có đủ khoảng hở phía trước. Sau mỗi đoạn phải STOP, chờ ổn định và đánh giá lại. Không lùi vô hạn đến khi hết chặn, không xóa bộ đếm chỉ vì vừa phát lệnh tiến; chỉ xóa sau một quãng thời gian tiến liên tục.

## Quy tắc hành vi đề xuất cho cấu hình hiện có

1. IR báo mất sàn luôn ưu tiên cao nhất: dừng và giữ lỗi đến RESET, kể cả đang lùi. Lỗi cảm biến cũng phải dừng; phục hồi xong đánh giá mới thay vì nối tiếp phần lùi còn lại.
2. Gặp vật ở ngưỡng dừng tiến: STOP trước, lấy bộ đo mới. Nếu phía trước chưa quá gần và một bên đủ trống thì quay tìm đường.
3. Phía trước quá gần: chuyển sang chuẩn bị lùi; chỉ lùi khi dữ liệu đủ và IR bình thường. Phanh trước khi đảo chiều. Dùng ngưỡng kết thúc lùi lớn hơn ngưỡng bắt đầu để tránh dao động tiến/lùi.
4. Hai bên đều chặn: có thể dùng lùi ngắn để tạo khoảng quay rồi đánh giá lại. Hết giới hạn cứu kẹt mà vẫn không thoát thì giữ dừng với lý do riêng.
5. Đang quay mà phía trước mới đo đã đủ trống: dừng quay, chờ ổn định, đo lại rồi tiến. Giữ hướng tránh nếu hướng đó vẫn đủ chỗ, tránh đổi trái/phải liên tục.
6. Giữ thời gian khởi động 5 giây. Không dùng ngưỡng khoảng cách chưa được hiệu chỉnh để tuyên bố bảo đảm tránh mọi vật.

**Giới hạn phần cứng trực tiếp liên quan đến lùi:** ba sonar trong cấu hình hiện tại không quan sát vùng sau; IR phía trước cũng không bảo đảm có sàn dưới đuôi khi lùi. Giới hạn thời gian chỉ giảm lượng di chuyển không quan sát được, không tạo ra khả năng phát hiện vật sau hoặc mép sàn phía sau. Để chạy lùi tự chủ trong môi trường không kiểm soát, nên bổ sung cảm biến khoảng cách sau và cảm biến chống rơi phía sau; encoder giúp kiểm soát quãng lùi. Với phần cứng hiện tại, kiểm tra lùi trên sàn phẳng rộng, có người giám sát và vùng phía sau đã được kiểm tra.

## Kiểm tra cần có

- Đường trống: tự tiến sau khởi động; chắn phía trước: dừng, chọn đúng bên, thoát vật rồi tiến tiếp.
- Vật quá gần: có STOP trước lùi; hai bánh lùi đúng; hết thời hạn phải STOP ngay cả khi vật vẫn gần; bộ đo cũ không tự khởi động lại.
- IR xuất hiện trong từng trạng thái chuẩn bị lùi/lùi/ổn định: dừng, không tự xóa lỗi. Timeout và dữ liệu cũ lúc lùi: cũng dừng.
- Kẹt kéo dài: đạt giới hạn phải giữ dừng; không lặp lùi/quay vô hạn. Dữ liệu gần ngưỡng phải không tạo rung tiến/lùi liên tục.
- Kiểm tra mốc thời gian chính xác, giá trị khoảng cách đúng ngưỡng, và tràn bộ đếm `micros()` ở mô phỏng. Kiểm tra riêng GPIO chiều motor và STOP trên robot.
- Đo khoảng dừng và quãng lùi thật với nguồn/tải/sàn đang dùng. Test trên máy chỉ chứng minh quyết định và GPIO mô phỏng, không chứng minh khoảng dừng cơ khí hoặc an toàn toàn thân.

## Đối chiếu tài liệu trong dự án

Tại thời điểm đọc ban đầu, README/đặc tả mô tả đoạn quay 150 ms nhưng `include/boot_drive.hpp` đặt giới hạn 1.000.000 µs và `src/boot_drive.cpp` dừng quay khi thấy đường; mã còn đếm riêng các đoạn bị lỗi sonar. Cần cập nhật hướng dẫn theo hành vi cuối cùng của lần sửa này. Các tuyên bố CV05 cũ là lịch sử khi mâu thuẫn với tính năng lùi mới; không nên coi chúng là kết quả nghiệm thu phần cứng cho phiên bản mới.
