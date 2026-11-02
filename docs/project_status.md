# Tiến độ — autonomy-v4, 03/11/2026

Đã triển khai firmware vận hành tự động và build lại firmware autonomy-v4. Chưa nạp lên board trong phiên này; chưa xác nhận bản mới khắc phục hoàn toàn hiện tượng quay nhích trên robot.

| Hạng mục | Trạng thái |
|---|---|
| Khởi động rồi tự đi, không cần Serial | Đã triển khai |
| Gặp vật ≤30 cm: dừng → lùi → quay → tiến | Đã triển khai |
| Ghi nhớ đã lùi, tránh lặp lùi thay vì quay | Đã triển khai |
| Ngưỡng nhả lùi 35 cm để không kết thúc ngay khi bắt đầu ở25–30 cm | Đã triển khai |
| Quay tối thiểu800ms, xác nhận hai mẫu trống; nguy hiểm vẫn ngắt ngay | Đã triển khai |
| Sau lùi bắt buộc quay trước tiến, giữ bước quay qua lỗi sonar/sát bên | Đã triển khai |
| Đổi hướng khi thử nhiều lần không thoát và hướng đối diện đủ chỗ | Đã triển khai |
| Hết ngân sách: tự chờ đường, không yêu cầu RESET | Đã triển khai; không cấp thêm lượt lùi mù |
| Sonar lỗi kéo dài rồi phục hồi: tự xác nhận và chạy lại | Đã triển khai |
| IR, sát bên, lệnh cũ và thời hạn motor | Giữ bảo vệ; IR/CONTROL_TIMEOUT cần xử lý rồi RESET |
| Kiểm thử phần mềm | 13 nhóm + 17 kịch bản bổ sung = 30 lượt đạt |
| Build mới | Build SUCCESS (clean build toàn bộ ở v2), RAM21.400 byte, Flash295.601 byte |
| Bản đồ, encoder, phủ phòng, dock, góc quay đo được | Chưa triển khai/chưa có phần cứng tương ứng |

Phần điều hướng được tái cấu trúc trên các module đang có; giữ driver và các khóa motor, không thay toàn bộ dự án bằng code mẫu khác. Các kiểm tra đã cập nhật cho hành vi mới; ca quay độc lập dùng cấu hình tắt lùi để tách kiểm tra chọn hướng, còn nhóm autonomy và main/IRQ/GPIO kiểm tra cấu hình mặc định lùi trước quay.

Tài liệu chính: [thiết kế và nguồn nghiên cứu](autonomy_design.md), [đặc tả](spec.md), [build/kiểm thử](validation_current.md), [rủi ro](risk_review.md), [CV lịch sử](cv_history.md).

Bản này sẵn sàng để nạp từ PlatformIO. Không yêu cầu người dùng chạy RESET từng bài; vẫn chưa có căn cứ chứng nhận quãng dừng, lực quay, sàn phía sau hoặc khả năng chống rơi toàn thân chỉ bằng host tests.
