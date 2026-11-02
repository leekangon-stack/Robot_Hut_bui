# Tóm tắt các mốc CV và dọn tài liệu — 02/11/2026

Các README CV02/CV03/CV04 và ticket CV03–CV05 đã được gộp thông tin cần giữ vào đây rồi xóa vì hướng dẫn vận hành cũ trùng lặp hoặc trái với bản hiện tại. Hướng dẫn dùng hiện nay nằm ở [README](../README.md) và [đặc tả](spec.md).

## Thông tin cần giữ

- CV01: người dùng đã xác nhận IR khi robot đứng yên; không suy ra ngắt bánh đang chạy đã nghiệm thu. Báo cáo: [CV01](validation.md).
- CV02: log từng cho thấy READY, phục hồi trong hạn, giữ FAULT_HELD khi hết 2 giây và ưu tiên IR. Chưa xác nhận tất cả bài được lặp đủ 3 lần. Báo cáo: [CV02](validation_cv02.md).
- CV03: người dùng từng báo 4 bài chạy sàn đạt, dừng cách cảm biến khoảng 25 cm; lỗi phía trước ≤10 cm đã được quan sát qua bánh/log ở phiên bản cũ. Chưa xác nhận mọi bài lặp 3 lần hoặc đầy đủ IR/sonar khi chạy. Báo cáo: [CV03](validation_cv03.md).
- CV04: từng ghi nhận đôi lúc không tiến lại trên sàn dù nhìn thấy đường trống, kê bánh hoạt động đúng; thiếu log nên chưa chốt nguyên nhân. Ngưỡng STOP được đổi từ 25 lên 30 cm, mục tiêu đứng hẳn cách vật ≥15 cm chưa được nghiệm thu. Xem [CV04](validation_cv04.md), [hiệu chỉnh STOP30](validation_stop30.md).
- CV05: bản đầu quay từng đoạn 150 ms (yêu cầu STOP tại 149 ms), nghỉ 200 ms; hiện đã thay bằng quay liên tục có giới hạn 1 giây, bảo vệ thời hạn tại 995 ms. Không áp dụng lại thông số 149/150 ms từ hồ sơ cũ. Báo cáo: [CV05](validation_cv05.md).

Giữ các báo cáo validation và [đặc tả 1.3 lịch sử](spec_v1_3_history.md) vì chứa bằng chứng kiểm thử, phép đo và mã ca T01–T31 còn được dẫn trong tests. Không xóa kiểm thử chỉ vì tên chứa CV.

## Các file đã bỏ

- README_cv02_history.md
- README_cv03_history.md
- README_cv04_25cm_history.md
- README_cv04_stop30_history.md
- ticket_cv03.md
- ticket_cv04.md
- ticket_cv05.md

## Phản hồi mới về quay

Ngày 02/11/2026, người dùng báo robot chỉ nhích một chút rồi dừng. Chưa có log lúc xảy ra, chưa xác nhận firmware trên board khớp bản đang kiểm tra. Đây là vấn đề đang mở, không được coi là đã sửa chỉ vì mô phỏng đạt.
