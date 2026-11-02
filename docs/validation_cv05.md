# CV05 — Triển khai và kiểm tra15/10/2026

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

## Phạm vi

Đặc tả1.3, phạm vi CV05 (đã tóm tắt tại docs/cv_history.md): T03/T06–T14, T16–T19. Kế thừa STOP30/restart35/bên15/lỗi10cm, IR ưu tiên và lịch đo/log. Người dùng cho tiếp tục CV05; mục tiêu CV04 đứng hẳn≥15cm vẫn chờ nghiệm thu bản hiệu chỉnh, không coi là đã qua.

Ranh giới đã chốt sensor/time → motion/state/reason và GPIO/IRQ/Serial. Không kiểm tra private, không giả lập các lớp điều khiển nội bộ. Không có glossary/ADR/AGENTS/CODING_STANDARDS/CONTRIBUTING trong repo.

## TDD

Các vòng RED quan sát được trước thay đổi tương ứng:

1. T06: bộ đo mới sau dừng phải chọn trái khi chỉ trái đủ30cm. CV04 chỉ STOP nên thất bại; thêm chọn hướng/gate dữ liệu mới thì qua.
2. T07–T09: chọn phải, bên30cm bao gồm bằng ngưỡng, chênh5cm ưu tiên trái; thất bại trước mở rộng quyết định, sau đó qua.
3. T12/T14: đúng150ms phải hết đoạn quay, giữ STOP200ms, dữ liệu kích trước mốc ổn định không được cho tiến; thất bại trước máy trạng thái turning/settling, sau đó qua.
4. T10: hướng cũ còn≥30cm phải giữ dù bên kia rộng hơn; thất bại trước lưu hướng, sau đó qua.
5. T11: không bên đủ phải FAULT_HELD; thất bại trước NO_ESCAPE, sau đó qua.
6. T13: bên đang quay≤15cm ngắt sớm; thất bại trước guard, sau đó qua.
7. Bảo vệ8đoạn và reset hướng/bộ đếm sau2giây tiến liên tục: có ca thất bại trước guard/reset, sau đó qua. Đây là bảo vệ cần thiết theo đặc tả, CV06 vẫn chờ kiểm chứng đầy đủ độc lập.
8. Logger: giao diện chưa có DIR/TURNS khiến test compile đỏ; thêm snapshot hướng/bộ đếm tại thời điểm event, test qua.

Các ca bổ sung T16/T17 IR lúc quay/chờ; T18/T19 lỗi/hồi phục khi đang quay; lỗi trước≤10cm; micros rollover và các hồi quy CV01–CV04 đều qua. Không tuyên bố mọi ca hồi quy từng đỏ.

## Kiểm tra tích hợp

10nhóm host tests C++17 -Wall -Wextra -Werror -pedantic, nhóm startup_runtime có3kịch bản độc lập. ECHO qua IRQ/sonar/main điều khiển GPIO đối chiều cả trái/phải; mỗi pivot về tất cảLOW và chờ≥200ms trước lệnh chuyển động tiếp. IR ngắt quay/chờ kể cả Serial không có chỗ ghi, LOW/đường trống không xóa lỗi. Test cũ “bị chặn luônSTOP” được cập nhật thành khôngForward, cho phép quay theo CV05; không giảm bảo vệ trước/bên/IR.

Review ban đầu phát hiện pivot150020µs vượt giới hạn150ms; không chấp nhận bằng cách nới test. Đã thêm test GPIO giữ nguyên trần≤150000µs, quan sát RED trên code150ms. Sửa thời điểm phát STOP sớm ở149000µs để có1ms dự phòng lịch vòng lặp. Test điều khiển kiểm tra148999 còn quay,149000 STOP; test GPIO bước1ms vẫn≤150000µs và chờ≥200ms. Tất cả10nhóm và2kịch bản IR bổ sung GREEN sau sửa. Đây là giới hạn trong harness có cadence1ms, không chứng minh độ trễ vật lý khi ESP bị chặn lâu; phải đo T12 thực tế. Không thay đặc tả tối đa150ms.


Host tests không chứng minh góc quay, trượt, quãng dừng, điện áp reset hoặc bao phủ IR toàn thân. Log không có feedback encoder và không lưu ngoại tuyến.

## Build

PlatformIO SUCCESS, exit0: espressif32@6.12.0, Arduino3.20017.241212+sha.dcc1105b, esp32-s3-devkitc-1. RAM21,360/327,680byte (6.5%); flash293,333/3,342,336byte (8.8%). Telemetry tắt bằng cấu hình chính thức. Mirror đầu có lỗi checksum, đã tải lại từ mirror khác và giữ kiểm tra checksum. Chưa nạp robot thật.

## Review

Mốc CV04: f2e37a7558d301a46f0db4b9594380b92fc0087d. git diff f2e37a7558d301a46f0db4b9594380b92fc0087d...HEAD. Đã review độc lập diff đếne5c8250, sau đó review lại sửa a921e00.

## Standards

Không có finding cần sửa. FSM typed, motor tập trung sau SafetyRuntime; log hữu hạn8sự kiện, tối đa32byte/lượt, kiểm tra buffer; test public/IRQ/GPIO. Review delta149ms vẫn không có finding. Reviewer tự chạy10nhóm+2kịch bảnIR đều qua.

## Spec

Review đầu có1findingP2: GPIO150020µs vượt yêu cầu150ms. Đã quan sát test nghiêm≤150000µs đỏ trước sửa; thêm149msdeadline với1ms dự phòng, test xanh. Reviewer xác nhận finding đã đóng, không còn actionablefinding. Các yêu cầu chọn/giữ hướng, bộ đo mới, hồi phục/IR/lỗi và guard khớp1.3. Giữ giới hạn chứng minh: cadenceESP thật/chuyển động/quãng dừng≥15cm còn chờ nghiệm thu.

Tổng cuối: Standards0finding; Spec0finding còn mở,1P2 đã sửa. Không khẳng định test mô phỏng là chứng minh thời gian vật lý tuyệt đối.

## Còn lại

Chưa test/nạp robot thật trong phiên. Kiểm tra chiều pivot trên giá kê; đo hiệu chỉnh STOP30cm đủ≥15cm trước quay gần vật trên sàn; kiểm tra200ms thân thật đã ổn định chưa. CV06 kiểm chứng thêm T22–T25, CV07 ưu tiên đồng thời, CV08 nghiệm thu tổng. Không đổi ngưỡng/PWM/lịch sonar, không tự lùi/quay90°/chạy30giây, chưa đăng GitHub.
