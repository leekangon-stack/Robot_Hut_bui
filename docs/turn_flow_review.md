# Kiểm tra và sửa luồng quay — 02/11/2026

> Báo cáo bản sửa quay trước autonomy-v2. Luồng hiện hành có lùi trước quay và tự phục hồi: xem [thiết kế mới](autonomy_design.md).

## Luồng thực thi

1. main gọi SafetyRuntime.observeIr: kiểm tra IR, tuổi lệnh 50 ms và thời hạn đoạn; có lỗi thì ngắt GPIO.
2. SonarRuntime.poll nhận cạnh ECHO, cập nhật RangeBank. Mẫu lỗi/quá cũ chuyển sang phục hồi, không coi là đường trống.
3. BootDrive.tick kiểm tra lỗi giữ, dữ liệu cảm biến, khóa sát bên trước khi xử lý quay.
4. Khi cần tránh, chọn bên ≥30 cm. Khởi tạo thời điểm quay, xóa xác nhận đường trống, ghi nhận ngân sách đoạn.
5. Trong quay, IR/lỗi cảm biến/sát bên/phía trước quá gần vẫn ngắt. Kết thúc bình thường khi đường trống đã xác nhận hoặc hết giới hạn thời gian.
6. SafetyRuntime nhận lệnh kèm thời điểm tạo và thời hạn cố định; xuất GPIO đối chiều hai bánh, chỉ ghi lại khi lệnh đổi.
7. Sau kết thúc đoạn: dừng ít nhất 200 ms, lấy bộ mẫu sau ổn định rồi mới đánh giá tiến/quay/lùi tiếp.

## Vấn đề tái hiện và bản sửa

Code cũ kết thúc quay chỉ bằng một mẫu giữa mới ≥35 cm. Tái hiện với trái 50, giữa 20, phải 20 cm; bắt đầu quay trái rồi giữa báo 50 cm tại 11 ms: lập tức STOP/SETTLING. Cùng vấn đề có ở quay phải. Đây là sự nhạy với mẫu báo trống thoáng qua; kiểm thử giữ đầu vào cố định không phát hiện được.

Bản sửa yêu cầu hai mẫu giữa khác thời điểm kích, liên tiếp ≥35 cm trong đoạn quay. Đọc lại một mẫu không tăng số xác nhận; một mẫu <35 cm xóa chuỗi; mỗi đoạn quay mới bắt đầu chuỗi mới. Các điều kiện nguy hiểm vẫn dừng ngay, không cần chờ hai mẫu. Giới hạn quay và ngân sách tránh giữ nguyên.

Đổi này có thể làm robot quay thêm khoảng một chu kỳ giữa (~195 ms) khi vừa thấy đường trống. Không bảo đảm góc quay; vẫn cần kiểm tra khả năng vượt qua cửa hẹp và vùng thân quét. Nếu sonar báo lỗi hoặc sát bên thật, robot vẫn phải dừng; bản sửa không che các nguyên nhân đó.

## Bằng chứng và giới hạn

26 lượt host tests đạt, gồm thử một mẫu trống thoáng qua ở cả hai hướng qua main/IRQ/GPIO, xác nhận đường trống, đọc lại mẫu, ngưỡng 35 cm, tràn đồng hồ và các khóa dừng hiện có. PlatformIO build thành công: RAM 21.384 byte, Flash 295.137 byte.

Chưa nạp firmware hoặc đo robot thật. Đã sửa trường hợp ngắt quay sớm tái hiện trong code; không khẳng định đã xác định toàn bộ nguyên nhân robot thực tế nhích rồi dừng.
