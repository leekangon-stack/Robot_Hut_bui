> Hiện hành autonomy-v4 (03/11/2026): tăng thời gian quay tối thiểu từ400ms lên800ms; tối đa1giây, giữ dừng bảo vệ. Các đoạn v3 bên dưới ghi lại thiết kế trước hiệu chỉnh.

# Thiết kế vận hành tự động và lùi–quay — 02/11/2026

## Mục tiêu và phạm vi đã triển khai

Bản autonomy-v3 thay luồng vận hành cần RESET sau lỗi tránh bằng tự đánh giá/phục hồi có điều kiện. Tái cấu trúc phần quyết định điều hướng hiện có, giữ cơ chế thu sonar, xuất GPIO tập trung và timer bảo vệ motor. Không viết lại driver chỉ để làm lại dự án; bản v2 đã clean/build toàn bộ; bản v3 build lại sau sửa điều kiện lùi–quay.

Lùi–quay trong bản này là **lùi thẳng ngắn, dừng, rồi quay tại chỗ**. Không cho vừa lùi vừa xoay theo cung vì vùng phía sau chưa có cảm biến và chưa biết quãng đường/góc quay thật.

```mermaid
flowchart TD
  A[Bật nguồn và chờ 5 giây] --> B[Đánh giá cảm biến và đường]
  B -->|Đủ trống và không còn bước quay| C[Tiến]
  C -->|Trước chặn| D[Dừng và đo lại]
  D -->|Còn chặn ≤30 cm| E[Ổn định rồi lùi ngắn]
  E --> F[Dừng 200 ms và lấy mẫu mới]
  F -->|Trước >18 cm, bên ≥30 cm| G[Quay tìm hướng]
  G --> H[Dừng và đo lại]
  H --> B
  B -->|Hết ngân sách hoặc chưa có lối| W[Chờ đường 3 giây]
  W --> B
  B -->|Sonar lỗi| S[Dừng và tự xác nhận lại cảm biến]
  S --> B
```

Sơ đồ lược bỏ khóa IR, timer và sát bên: các khóa này được kiểm tra trước hành vi di chuyển, không bị bỏ qua khi đang phục hồi.

## Căn cứ nghiên cứu

Nav2 tách các hành vi Spin, BackUp, Wait và hỗ trợ kiểm tra va chạm trong Behavior Server. Dự án tham khảo cách tổ chức từng hành động hữu hạn và chờ đánh giá lại, không cài ROS/Nav2 lên ESP32 và không tuyên bố có costmap/định vị như Nav2. [Tài liệu Nav2 chính thức](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/).

Datasheet HC-SR04 ghi dải 2–400 cm, góc đo khoảng 15°, đề nghị chu kỳ đo hơn 60 ms và điều kiện bề mặt phù hợp. Vì vậy giữ kích tuần tự 65 ms, không tăng tần số để che phản xạ kém và không đổi timeout thành đường trống. Việc không có echo lúc xoay vẫn có thể làm robot dừng; chỉ viết lại thuật toán không tạo được thông tin khoảng cách bị thiếu. [Datasheet HC-SR04 của Elecfreaks, bản lưu tại SparkFun](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf).

L298 dùng hai cầu điều khiển motor và ngõ enable riêng. Với dây hiện tại, firmware đặt chiều bằng GPIO; không có encoder để đo lực/tốc độ. Thêm thời gian quay không chứng minh tăng mô-men. Giữ dừng trước đổi chiều, không tự đổi cấu hình nguồn hoặc chân EN. [Datasheet L298 của ST](https://www.st.com/resource/en/datasheet/l298.pdf).

## Những thay đổi quyết định

1. Khi phải tránh vật ở trước ≤30 cm, lùi trước lần quay đầu. Cờ hoàn tất lùi giữ qua bước dừng/đo để bước kế tiếp chọn quay, không liên tục chọn lại lùi.
2. Ngưỡng kết thúc lùi do đường trống tăng từ 25 lên 35 cm. Nếu giữ ngưỡng cũ khi bắt đầu lùi ở 25–30 cm, echo kế tiếp có thể kết thúc lùi gần như ngay lập tức.
3. Hai đoạn quay chưa tìm được đường có thể yêu cầu lùi bổ sung nếu còn ngân sách. Hướng cũ được giữ trong lượt tránh; sau hơn hai lần thử kể từ lùi gần nhất, thử hướng đối diện nếu cả hai đều ≥30 cm.
4. Hết ngân sách → WAIT_FOR_PATH, không FAULT_HELD. Sau 3 giây cần mẫu mới để xét lại; chỉ tiến khi phía trước ≥35 cm, bên an toàn và không còn bước quay bắt buộc. Chờ không cấp thêm lượt lùi/quay khi đường vẫn không đổi.
5. Lỗi sonar hết cửa sổ 2 giây → đứng chờ 1 giây rồi xác nhận lại từ đầu. Xóa chuỗi xác nhận cũ, yêu cầu 3 mẫu mới hợp lệ liên tiếp trên từng kênh. Khi phục hồi, dừng ổn định rồi lấy mẫu mới trước di chuyển.
6. IR và CONTROL_TIMEOUT vẫn giữ dừng đến xử lý/RESET. “Không RESET sau mỗi lần tránh” không đồng nghĩa tự xóa lỗi mất sàn hoặc mất điều khiển.

## Giới hạn và nâng cấp kế tiếp

Đây là điều hướng phản ứng với vật cản. Chưa có lộ trình theo tọa độ, quay chính xác 90°, phủ phòng, về dock hoặc phát hiện bánh kẹt thật. Chưa khẳng định bản này hết hiện tượng nhích trên robot khi chưa nạp và quan sát chuyển động thực.

Ưu tiên phần cứng để nâng mức tự chủ: cảm biến sau và chống rơi sau, encoder hai bánh, điều khiển tốc độ qua EN/PWM và nguồn motor phù hợp. Các thay đổi đó cần thông số motor/nguồn và đấu dây xác nhận; không được giả lập bằng tăng thời gian lùi mù.

## Sửa theo phản hồi thực tế: autonomy-v3

Đã tái hiện C=10 → lùi → C=50 → tiến thẳng trước quay trong code v2. V3 đặt turnRequired_ khi bắt đầu lùi, chỉ xóa khi quay kết thúc bình thường. Luồng mới: lùi → dừng/đo mới → quay → dừng/đo mới → tiến. Cờ tồn tại qua ngắt cảm biến/sát bên để tránh bỏ qua bước quay.

Quay bình thường tối thiểu400ms trước khi chấp nhận hai mẫu báo trống; tối đa1giây. Dừng nguy hiểm vẫn xảy ra ngay. Đây là thời gian lệnh, không phải xác nhận góc hoặc bánh đã quay thật.
