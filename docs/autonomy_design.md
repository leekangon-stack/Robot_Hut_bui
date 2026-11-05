> Hiện hành autonomy-v4 (cập nhật 04/11/2026): quay trước, chỉ lùi khi quá sát; thoát khóa sát bên bằng đoạn quay xa/lùi ngắn; bỏ các đoạn chờ cứng. Quay tối thiểu 800 ms, tối đa 1 giây, giữ dừng bảo vệ. Các đoạn v3 ở cuối ghi lại thiết kế trước hiệu chỉnh.

# Thiết kế vận hành tự động, tránh vật và thoát khóa — 04/11/2026

## Mục tiêu và phạm vi đã triển khai

Bản autonomy-v3 thay luồng cần RESET sau lỗi tránh bằng tự đánh giá/phục hồi có điều kiện. Bản cập nhật 04/11/2026 sửa hai việc rút ra từ log chạy thật: robot kẹt vĩnh viễn trong khóa sát bên, và lùi trước cả khi quay được. Giữ cơ chế thu sonar, xuất GPIO tập trung và timer bảo vệ motor; không viết lại driver.

Lùi trong bản này là **lùi thẳng ngắn, dừng, rồi quay tại chỗ**. Không cho vừa lùi vừa xoay theo cung vì vùng phía sau chưa có cảm biến và chưa biết quãng đường/góc quay thật.

```mermaid
flowchart TD
  A[Bật nguồn và chờ 5 giây] --> B[Đo cảm biến]
  B --> C[Tiến]
  C -->|Trước ≤30 cm| D[Dừng, phanh 200 ms, đo mới]
  D -->|Trước >18 cm và còn bên ≥30 cm| G[Quay tìm hướng]
  D -->|Trước ≤18 cm hoặc không bên nào ≥30 cm| E[Lùi ngắn]
  E --> F[Phanh 200 ms, đo mới]
  F --> G
  G --> H[Phanh 200 ms, đo mới]
  H --> C
  C -->|Một bên ≤15 cm| L[Khóa sát bên: dừng, phanh 200 ms]
  L --> X[Một đoạn thoát: quay xa bên chặn hoặc lùi ngắn, luân phiên]
  X --> Y{Cả hai bên >18 cm?}
  Y -->|Chưa| L
  Y -->|Rồi| H
  G -->|Hết 8 lượt quay| W[Chờ 1 giây, cấp lại lượt quay]
  W --> D
  B -->|Sonar lỗi| S[Dừng và tự xác nhận lại cảm biến]
  S --> B
```

Sơ đồ lược bỏ khóa IR, timer và các chi tiết ngân sách: các khóa này được kiểm tra trước hành vi di chuyển, không bị bỏ qua khi đang phục hồi hay đang thoát khóa.

## Căn cứ nghiên cứu

Nav2 tách các hành vi Spin, BackUp, Wait và hỗ trợ kiểm tra va chạm trong Behavior Server. Dự án tham khảo cách tổ chức từng hành động hữu hạn và chờ đánh giá lại, không cài ROS/Nav2 lên ESP32 và không tuyên bố có costmap/định vị như Nav2. [Tài liệu Nav2 chính thức](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/).

Datasheet HC-SR04 ghi dải 2–400 cm, góc đo khoảng 15°, đề nghị chu kỳ đo hơn 60 ms và điều kiện bề mặt phù hợp. Vì vậy giữ kích tuần tự 65 ms, không tăng tần số để che phản xạ kém và không đổi timeout thành đường trống. Việc không có echo lúc xoay vẫn có thể làm robot dừng; chỉ viết lại thuật toán không tạo được thông tin khoảng cách bị thiếu. [Datasheet HC-SR04 của Elecfreaks, bản lưu tại SparkFun](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf).

L298 dùng hai cầu điều khiển motor và ngõ enable riêng. Với dây hiện tại, firmware đặt chiều bằng GPIO; không có encoder để đo lực/tốc độ. Thêm thời gian quay không chứng minh tăng mô-men. Giữ dừng trước đổi chiều, không tự đổi cấu hình nguồn hoặc chân EN. [Datasheet L298 của ST](https://www.st.com/resource/en/datasheet/l298.pdf).

## Bằng chứng từ log thực tế 04/11/2026

Hai lần chạy cho cùng một kiểu hỏng:

- Lần 1: đang quay trái với R=15,6 cm, 64 ms sau R còn 11,9 cm. Khóa sát bên bật lúc t=10,56 s; robot đứng im đến hết log (khoảng 10 giây), R giữ 12,5 cm.
- Lần 2: đang tiến, C=30,5 cm (chưa tới ngưỡng dừng), R giảm 28 → 19,5 → 15,0 cm. Khóa bật lúc t=10,56 s; robot trôi thêm đến R=10,8 cm rồi đứng im đến hết log (khoảng 7 giây).

Nguyên nhân: khóa sát bên chỉ nhả khi cả hai bên >18 cm, nhưng khi khóa đang giữ thì mọi chuyển động, kể cả chuyển động để thoát, đều bị cấm. Robot không đi đâu nên số đo không bao giờ đổi, và khóa tự giữ chết. Cột `PINS=` khớp `MOTOR=` ở mọi trạng thái (tiến 1010, lùi 0101, quay trái 0110), nên lỗi này nằm ở logic, không ở xuất GPIO.

Cũng từ các log này: robot lùi dù trái đã trống (C≈22 cm, L≈43 cm) vì quy tắc cũ ép lùi một lần trước lần quay đầu tiên. Từ lúc dừng đến lúc bắt đầu quay mất khoảng 1,2 giây.

## Những thay đổi quyết định

1. **Quay trước, lùi sau.** Phía trước ≤30 cm: dừng, phanh 200 ms, đo mới. Nếu C>18 cm và có bên ≥30 cm thì quay luôn. Chỉ lùi khi C≤18 cm hoặc không bên nào ≥30 cm. Trong mô phỏng, từ lúc dừng đến lúc bắt đầu quay còn khoảng 0,4 s (log thật: 1,2 s). Phanh 200 ms bắt đầu ngay khi dừng từ chuyển động tiến (cấu hình mặc định), để rút ngắn mà không mất khoảng phanh mà đặc tả yêu cầu trước mọi chuyển động mới.
2. **Thoát khóa sát bên.** Khóa vẫn dừng ngay và phanh đủ, nhưng sau đó robot tự thoát bằng từng đoạn ngắn, luân phiên (xem mục dưới) cho tới khi cả hai bên >18 cm.
3. **Không còn đoạn chờ cứng thay vì hành động.** WAIT_FOR_PATH rút từ 3 giây xuống 1 giây và cuối mỗi chu kỳ cấp lại ngân sách quay, bỏ cờ bắt buộc quay. Nếu không, trường hợp C trong khoảng 30–35 cm (không thể bắt đầu tiến) kết hợp hết 8 lượt quay (chỉ xóa sau 2 giây tiến liên tục) sẽ khóa vĩnh viễn.
4. **Ngân sách lùi mù trả lại theo thời gian.** Tối đa 2 đoạn, trả lại 1 đoạn mỗi 5 giây. Vẫn giới hạn tốc độ lùi vào vùng sau chưa quan sát, nhưng không còn cạn vĩnh viễn.
5. Ngưỡng kết thúc lùi do đường trống là 35 cm (không đổi). Nếu giữ ngưỡng 25 cm khi bắt đầu lùi ở 25–30 cm, echo kế tiếp có thể kết thúc lùi gần như ngay lập tức.
6. Lỗi sonar hết cửa sổ 2 giây → đứng chờ 1 giây rồi xác nhận lại từ đầu. Xóa chuỗi xác nhận cũ, yêu cầu 3 mẫu mới hợp lệ liên tiếp trên từng kênh. Khi phục hồi, dừng ổn định rồi lấy mẫu mới trước di chuyển.
7. IR và CONTROL_TIMEOUT vẫn giữ dừng đến xử lý/RESET (quyết định đã chốt). "Không RESET sau mỗi lần tránh" không đồng nghĩa tự xóa lỗi mất sàn hoặc mất điều khiển.

## Thoát khóa sát bên: lựa chọn thiết kế

Chọn từng đoạn ngắn có điều kiện dừng, thay vì cho phép chuyển động tự do trong vùng cấm:

- **Quay xa bên bị chặn** có hiệu quả khi vật chắn là tường song song hướng đi, vì lùi thẳng không làm tăng khoảng cách tới tường. **Lùi ngắn** hiệu quả khi vật nằm phía trước-bên. Hai kiểu luân phiên để không lặp mãi một cách không hiệu quả.
- Chỉ quay khi bên kia ≥30 cm và C>18 cm; cả hai bên bị chặn thì chỉ lùi.
- Đoạn bị cắt ngay khi bên bị chặn xấu đi hơn 3 cm, bên kia xấu đi hơn 3 cm, hoặc (khi quay) phía trước ≤18 cm. Ngưỡng 3 cm lớn hơn dao động thường gặp của sonar trong log (khoảng 1–2 cm). Mẫu ngoại lệ lớn hơn (ví dụ L=39,2 giữa các giá trị khoảng 46 cm) có thể cắt đoạn thoát sớm; khi đó robot chỉ dừng, đo mới và thử bước kế tiếp.
- Mỗi đoạn kết thúc bằng phanh 200 ms và bộ đo mới, nên không có chuyển động nối tiếp mù. Đoạn lùi thoát đặt cờ bắt buộc quay như mọi lần lùi.
- Đoạn thoát có thời hạn riêng cho timer motor, và mọi lỗi (IR, sonar, CONTROL_TIMEOUT) ngắt nó như các chuyển động khác.

Giới hạn cần biết: chưa có mô hình hình học thân robot và vị trí cảm biến. Khi quay tại chỗ, đuôi phía bên bị chặn có thể quét ra phía vật; cảm biến bên nghiêng khoảng 45° ở phía trước nên không thấy vùng đó. Điều kiện "xấu đi hơn 3 cm" giảm rủi ro này nhưng không loại bỏ. Lùi vẫn là chuyển động mù vì chưa có cảm biến sau. Các thử nghiệm đầu cần có người đứng cạnh.

## Giới hạn và nâng cấp kế tiếp

Đây là điều hướng phản ứng với vật cản. Chưa có lộ trình theo tọa độ, quay chính xác 90°, phủ phòng, về dock hoặc phát hiện bánh kẹt thật. Người vận hành quan sát robot quay khoảng 60–70° trong đoạn quay đầu tiên khi gặp vật; đây là ước lượng bằng mắt, chưa đo. Chưa khẳng định bản này hết hiện tượng nhích trên robot khi chưa nạp và quan sát chuyển động thực.

Ưu tiên phần cứng để nâng mức tự chủ: cảm biến sau và chống rơi sau, encoder hai bánh hoặc IMU, điều khiển tốc độ qua EN/PWM và nguồn motor phù hợp. Các thay đổi đó cần thông số motor/nguồn và đấu dây xác nhận; không được giả lập bằng tăng thời gian lùi mù.

Hướng tiếp theo, chưa triển khai: đường đi zigzag (luống chữ S: chạy làn, quay về một phía, dịch một đoạn ngắn, quay cùng hướng, đổi phía mỗi luống). Với phần cứng hiện tại góc quay chỉ theo thời gian nên các luống sẽ lệch dần; quay đúng 90° và giữ làn thẳng cần IMU như MPU6050. Việc này chờ hiệu chỉnh góc quay.

## Lịch sử: sửa theo phản hồi thực tế autonomy-v3

Đã tái hiện C=10 → lùi → C=50 → tiến thẳng trước quay trong code v2. V3 đặt turnRequired_ khi bắt đầu lùi, chỉ xóa khi quay kết thúc bình thường. Luồng mới: lùi → dừng/đo mới → quay → dừng/đo mới → tiến. Cờ tồn tại qua ngắt cảm biến/sát bên để tránh bỏ qua bước quay. Bản 04/11/2026 giữ quy tắc này và chỉ thêm một lối thoát: chu kỳ WAIT_FOR_PATH kết thúc thì bỏ cờ.

Quay bình thường tối thiểu 400 ms trước khi chấp nhận hai mẫu báo trống (v3), tăng lên 800 ms ở v4; tối đa 1 giây. Dừng nguy hiểm vẫn xảy ra ngay. Đây là thời gian lệnh, không phải xác nhận góc hoặc bánh đã quay thật.