# CV01 — Kết quả kiểm tra và code-review

> Hồ sơ lịch sử/tham khảo của lần triển khai ghi trong file; không đại diện đầy đủ cho bản hiện tại. Xem [tiến độ ngày 02/11/2026](project_status.md), [đặc tả hiện hành](spec.md) và [kiểm tra hiện hành](validation_current.md).

Ngày: 13/10/2026. Phạm vi: CV01 với sửa đổi M4=RESET vật lý và M6=INPUT_PULLUP.

## Test trên máy

Lệnh: python3 tests/run_tests.py. Hai nhóm test biên dịch bằng g++ C++17, -Wall -Wextra -Werror -pedantic; cả hai đạt.

Các vòng TDD có lỗi được quan sát trước khi sửa: IR HIGH chưa chặn tiến (T02); LOW sau HIGH chưa giữ lỗi (T28); khởi tạo GPIO chưa về dừng; adapter chưa xuất đúng yêu cầu chuyển động. Một bước trung gian còn lỗi compiler do hàm chưa được dùng; bộ chạy cuối dùng subprocess check=True để không chạy binary cũ nếu compile thất bại.

| Test | Bằng chứng hiện có | Phần còn chờ |
|---|---|---|
| T02 | HIGH ở khởi tạo chặn chuyển động, báo nguyên nhân | Thử IR/nguồn/GPIO thật |
| T15 | HIGH khi đang yêu cầu tiến ép GPIO giả lập về LOW | Dừng bánh thật, đo quãng dừng |
| T16 | HIGH ngắt yêu cầu quay cả hai chiều | Bánh thật đang quay; CV05 |
| T17 | HIGH khi yêu cầu dừng vẫn chốt lỗi | Tích hợp chờ đo/ổn định CV02/CV05 |
| T27 sửa đổi | Đối tượng mới sau reboot khởi tạo dừng; không có ký tự dừng | RESET thật và chu kỳ 5 giây CV03 |
| T28 | LOW không xóa lỗi; begin lặp lại không xóa; boot mới bỏ lỗi cũ | Chu kỳ 5 giây CV03 và phần cứng |

Thêm smoke test biên GPIO/Serial của firmware standalone: GPIO16 pullup, motor dừng, thông báo lỗi không khẳng định phân biệt mép và đứt OUT. Mô phỏng HIGH không chứng minh lỗi dây đã được phát hiện trên mạch thật.

## Standards

Review độc lập: không có phát hiện. Không có coding standards/AGENTS riêng. Quyết định an toàn tách khỏi GPIO; steady motion không ghi LOW/HIGH liên tục; đổi hướng xóa output cũ trước khi bật hướng mới.

## Spec

Review độc lập: không có lỗi chặn trong CV01. Giữ lỗi qua LOW/yêu cầu mới/begin đúng đặc tả; M4 và M6 đúng sửa đổi; không có serial command. Thiếu tự chạy 5 giây và tránh vật cản là phần CV03/CV05, không phải nghiệm thu CV01 đã hoàn thành toàn giai đoạn.

Fixed point: 31e3c71. Commit triển khai được review: 511f6e5. Hai review chạy riêng theo Standards và Spec.

## Trạng thái

Đã triển khai CV01 và kiểm tra trên máy; chưa nghiệm thu phần cứng. Chưa build ESP32 vì môi trường hiện tại không có PlatformIO/toolchain. Không upload hoặc tạo GitHub issue/PR. Phần khởi động 5 giây vẫn chờ CV03.

Skill tiếp theo: grill-me để chốt M1–M3, M5; implement + tdd cho CV02; code-review cuối CV02. Nếu test thật có lỗi, dùng diagnosing-bugs trước khi sửa.

Ghi chú ngày 14/10/2026: đây là báo cáo lịch sử CV01. CV02 đã có báo cáo riêng validation_cv02.md và build ESP32 thành công. Người dùng xác nhận CV01 qua test IR đứng yên; ngắt bánh đang chạy chưa nghiệm thu.
