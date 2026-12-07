# Kết quả bài làm thêm (Stretch)

## ST1 · nuScenes-mini: bù ego-motion

**Trạng thái: chưa chạy trên dữ liệu thật.** `stretch/nuscenes_project.py` đã được viết để đọc 10 sample liên tiếp của một scene `v1.0-mini`, chiếu `LIDAR_TOP` lên `CAM_FRONT` theo hai cách, tính median chênh pixel theo tốc độ xe và lưu JSON/hình. Máy hiện chưa có `nuscenes-devkit` hoặc dataset, nên chưa có `results/stretch_ST1.json` và chưa báo cáo số đo ST1.

Để chạy, cài các gói theo `docs/STRETCH.md`, tải và giải nén bộ `nuScenes v1.0-mini` theo giấy phép của nhà cung cấp, rồi chạy:

```powershell
.\.venv\Scripts\python.exe stretch/nuscenes_project.py --dataroot data/nuscenes --samples 10
```

Dataset không được commit vào repo.

## ST2 · Cross-correlation yaw-rate LiDAR ↔ odometry

`stretch/xcorr_offset.py` ước lượng yaw-rate của robot từ các tâm cọc chung giữa hai vòng quét liên tiếp trong S3. Một phép fit rigid 2D tìm góc quay của đám cọc trong hệ LiDAR; dấu ngược của góc đó là góc quay thân robot. Chương trình so chuỗi yaw-rate này với yaw-rate từ odometry qua một lưới độ trễ, rồi chọn độ trễ có tương quan Pearson lớn nhất.

Trên log MSHV `2A202604088`, kết quả là `tau = 146 ms`, với tương quan đỉnh `r = 0.551` trên 32 cặp tốc độ quay LiDAR. Ước lượng theo đối chiếu camera trong CP5 là `117.25 ms`, nên hai cách lệch nhau khoảng `28.75 ms`. Đây là ước lượng yếu: xe quay gần đều trong phần lớn S3, vì vậy chỉ các đoạn tăng/giảm tốc cung cấp thông tin về độ lệch; tương quan thấp và đỉnh không sắc. Kết quả ST2 không thay thế ước lượng CP5.

Khi robot đứng yên hoặc chỉ chạy thẳng, yaw-rate LiDAR gần 0 và ít biến thiên; cross-correlation không có tín hiệu quay đủ rõ để tìm lag. Cần chuyển động quay có biến thiên yaw-rate để phương pháp này có thông tin.

Minh chứng: `results/stretch_ST2.json`, `results/stretch_ST2.png`.

## ST3 · Độ phủ bàn cờ và tiêu cự

`stretch/calib_coverage.py` tạo hai bộ dữ liệu bàn cờ tổng hợp, mỗi bộ có 15 ảnh và nhiễu góc 0.2 pixel, rồi ước lượng ma trận nội tại bằng ràng buộc homography planar của Zhang. Bộ giữa ảnh dùng góc nhìn gần chính diện và vị trí gần tâm; bộ phủ ảnh dùng nhiều góc nghiêng và vị trí trải đều. Thí nghiệm dùng tiêu cự thật `fx = 1000 px`.

| Cách chụp | RMS tái chiếu | `fx` ước lượng | Sai số `fx` |
|---|---:|---:|---:|
| Bàn cờ gần giữa ảnh | 0.319 px | 2219.9 px | +121.99% |
| Bàn cờ phủ đều ảnh | 0.453 px | 978.1 px | −2.19% |

Bộ ảnh giữa có RMS thấp hơn nhưng tiêu cự sai rất nhiều vì các góc nhìn gần chính diện làm tiêu cự và độ sâu/pose từng ảnh khó tách biệt. Độ phủ vị trí kết hợp với góc nghiêng đa dạng làm nội tại được ràng buộc tốt hơn; RMS cao hơn một chút vẫn đi kèm tiêu cự gần giá trị thật hơn.

Minh chứng: `results/stretch_ST3.json`, `results/stretch_ST3.png`.
