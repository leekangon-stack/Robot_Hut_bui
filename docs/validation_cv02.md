# CV02 — Báo cáo kiểm tra

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

Ngày 14/10/2026. Nguồn yêu cầu: đặc tả 1.2, CV02 và M1/M2/M3/M5 đã chốt; M4/M6 giữ nguyên. Người dùng xác nhận CV01 qua test IR đứng yên, không suy diễn bánh đang chạy đã được nghiệm thu.

## Kết quả build

PlatformIO build THÀNH CÔNG cho esp32-s3-devkitc-1, espressif32 6.12.0, Arduino framework 3.20017.241212+sha.dcc1105b. ESP32-S3 N8 no PSRAM, GNU C++17 được chọn trong platformio.ini. Không nạp lên phần cứng trong phiên triển khai này.

RAM 20,176/327,680 byte (6.2%); flash 291,369/3,342,336 byte (8.7%). Lần build đầu tải toolchain; nguồn tải có checksum sai được PlatformIO từ chối và chuyển mirror, không bỏ kiểm tra checksum.

## TDD và test trên máy

Sáu nhóm test biên dịch C++17 với -Wall -Wextra -Werror -pedantic, đều đạt:

1. safety: hồi quy IR giữ dừng và không xóa lỗi khi LOW.
2. runtime: GPIO giả lập, IR ưu tiên khi siêu âm phục hồi; timeout từ trạng thái cho phép tiến buộc cả bốn GPIO động cơ về LOW.
3. ranges: T18–T21, chuỗi mẫu mới/cũ, hai kênh chưa đủ, lỗi đứt quãng, không gia hạn 2 giây, giữ lỗi sau hạn, đúng 500ms và >500ms, đúng 2 giây và trễ 1us, micros rollover.
4. sonar: kích lần lượt ≥65ms, NO_RISE/NO_FALL/BUSY/ngoài phạm vi/sai cạnh, 2cm/400cm, mẫu muộn/token cũ và hoàn tất tại đúng 30ms.
5. logger: không lặp sự kiện không đổi; dữ liệu lỗi hiện ?; Serial không có chỗ không ghi/chờ; lỗi NO_FALL xuất hiện và hết giữa hai snapshot vẫn có EVENT.
6. capture: gọi callback thật của adapter qua GPIO/ngắt giả lập; cạnh kênh không hoạt động không tạo mẫu, cạnh muộn không thay timeout, hàng đợi tràn làm mẫu không hợp lệ.

Các vòng đỏ được quan sát trước khi triển khai/sửa: timeout chưa dừng (T18), phục hồi chưa về READY (T19), mẫu quá 500ms chưa dừng (T21), chưa phát trigger đầu tiên, thiếu sự kiện lỗi thoáng qua (M5). Test sau sửa đều đạt. Test T20 kiểm tra giữ lỗi quá hạn/không gia hạn và đã đạt.

| Test | Đã kiểm chứng | Chưa kiểm chứng |
|---|---|---|
| T18 | Timeout chặn yêu cầu di chuyển và GPIO giả lập | Dừng bánh thật đang chạy |
| T19 | Ba mẫu mới liên tiếp trên cả ba cảm biến phục hồi ≤2 giây; vẫn cần đánh giá đường | Nối lại cảm biến thật và không tiếp tục quay thật |
| T20 | Thiếu một kênh/lỗi đứt quãng không phục hồi; hết hạn giữ lỗi đến boot mới | Gây lỗi/phục hồi trên mạch thật |
| T21 | Tuổi mẫu đúng 500ms chưa quá cũ, >500ms dừng và phục hồi | Độ trễ thực trên board/ISR |

## Standards

Review độc lập so với baseline CV01 9bebb5d. Không có vi phạm cứng. Có một góp ý nhẹ về số 65000UL lặp giữa lịch logic và thời gian trigger thật; đã tách thành hằng số dùng chung range_timing.hpp trong 45f92c4. Review cuối không còn phát hiện. Cấu hình gnu++17 trong d51d9d7 phù hợp chuẩn đã test.

## Spec

Review độc lập phát hiện một P2: lỗi từng cảm biến thay đổi khi trạng thái tổng RECOVERING không đổi có thể bị mất trước snapshot. Đã sửa bằng sự kiện channel/kind có hàng đợi giới hạn và test đỏ→xanh, giữ log không chặn; review lại không còn lỗi chặn. Trạng thái đánh giá sau phục hồi, deadline và IR giữ lỗi đúng đặc tả.

Commit triển khai 0af18f4; sửa review 45f92c4; chọn chuẩn build d51d9d7. Tổng phát hiện còn mở: Standards=0, Spec=0. Không có GitHub issue/PR hoặc push.

## Phạm vi và nghiệm thu

Firmware CV02 luôn yêu cầu Stop. READY là độ tin cậy cảm biến, không phải chứng nhận đường trống. INITIALIZING trước khi đủ mẫu không tự tạo chu kỳ 5 giây; phần đó thuộc CV03. IR dừng vẫn có ưu tiên khi siêu âm READY trở lại.

Chưa tuyên bố test T18–T21 trên robot thật hoàn tất. Làm test đứng yên theo README, mỗi tình huống ít nhất 3 lần. Test trên máy không chứng minh lực phanh, toàn bộ ISR đa lõi hoặc nguồn/mức áp đúng. Sau CV03/CV05 phải thử lại việc ngắt bánh đang tiến/quay.

Skill tiếp theo: nếu test phần cứng có lỗi, diagnosing-bugs. Nếu test CV02 đứng yên đạt, implement + tdd cho CV03, cuối công việc code-review. Không cần grill lại M1–M6 vì đã chốt, trừ khi có quyết định thiết kế mới cần thay đổi.
