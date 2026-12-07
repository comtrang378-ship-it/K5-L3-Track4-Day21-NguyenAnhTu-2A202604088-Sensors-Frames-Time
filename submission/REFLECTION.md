# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT/Codex | Đọc kiến trúc repo, hỗ trợ hoàn thiện CP4 trong `extrinsics.py`, rà soát các module `starter/` và đối chiếu báo cáo với kết quả trong `results/`. | Lần đầu AI xem riêng CP4 và chưa kiểm tra đủ các phụ thuộc CP2–CP3. Bộ test tích hợp làm lộ các lỗi ở cách lấy tâm ảnh, thứ tự nhân ma trận và dấu của ma trận đổi trục; các sai lệch này cũng khiến kết quả CP4 không đúng. Sau khi sửa, chạy lại test CP1–CP5 và xác nhận 34 test đạt. |

Tôi kiểm chứng các số trong báo cáo bằng cách đối chiếu với `results/cp1_sensors.json`, `cp4_extrinsics.json`, `cp5_time.json` và `cp5_deskew.json`. Tôi cũng chạy `pytest` cho CP1–CP5; cả 34 test đều đạt sau khi sửa.

## Việc tốn nhiều thời gian nhất

Tìm và sửa lỗi xuyên qua nhiều checkpoint mất thời gian nhất, vì phép chiếu CP4 phụ thuộc vào quy ước tọa độ CP3 và phép chuẩn hóa camera CP2. Chạy test theo từng nhóm giúp xác định lỗi nằm ở tầng nào trước khi kiểm tra lại CP4.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra đồng bộ timestamp camera–LiDAR trên robot thật: so sánh thời điểm phơi sáng của camera với thời điểm đo từng điểm trong vòng quét LiDAR khi robot đứng yên, chạy thẳng và quay. Tôi cũng sẽ kiểm tra lại độ lệch ngoại tại bằng các cọc ở nhiều khoảng cách.
