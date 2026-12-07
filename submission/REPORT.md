# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Lệch ngoại tại (extrinsics) giữa camera và LiDAR (xoay θ và/hoặc tịnh tiến d). Vì đứng yên nên không có lỗi thời gian hay chuyển động. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch thời gian (time offset τ) giữa timestamp camera và LiDAR. Khi robot di chuyển, điểm LiDAR được “nhìn” ở vị trí khác so với thời điểm chụp ảnh. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến ngang (d) của extrinsics. du ≈ b/Z → càng xa (Z lớn) thì lệch pixel càng nhỏ (∝ 1/Z). Lệch xoay θ gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian τ. Độ dịch thế giới ≈ v · τ → vận tốc càng lớn thì lệch càng lớn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay 90°/s) vì vận tốc góc lớn tạo độ lệch pixel rất lớn; S1 cũng rõ vì v cao. S0 gần như không nhạy. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (sai số nhỏ nhất). IMU tích phân hai lần nên trôi nhanh; giữ mẫu GNSS cuối sai bằng toàn bộ quãng đường đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
| --- | --- | --- | --- |
| camera | 29.99 | (9.61 s, 0.067 s), (11.74 s, 0.067 s) | — |
| LiDAR | 10.00 | không có | 76.86 |
| odom | 100.00 | không có | 9.84 |
| GNSS | 10.00 | (11.95 s, 3.10 s) | 2052.17 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 26.07, encoder 0.42, giữ mẫu GNSS cuối 45.0.

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc được tích phân hai lần (v = ∫a dt, s = ∫v dt). Bias hoặc nhiễu gia tốc → sai số vận tốc ∝ t → sai số vị trí ∝ t².

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
| --- | --- | --- | --- | --- | --- |
| Đứng yên: lệch ≈ 20–27 px (du giảm theo 1/Z) | Lệch extrinsics (cả xoay θ và tịnh tiến d) | Fit du = a + b/Z trên nhiều cọc ở các khoảng cách khác nhau; a → θ, b → d | θ = 1.375°, d hiệu chỉnh = 3.98 cm; RMS tái chiếu trước/sau khi sửa: 22.26 / 0.048 px | Ước lượng θ, d rồi cập nhật T_B_L | calib_corrected.json (T_B_L) / hàm hiệu chỉnh extrinsics |
| Khi chạy: lệch ≈ 0.176 m (S1), 0.089 m (S2) | Lệch thời gian τ giữa camera và LiDAR | So sánh độ dịch ở hai vận tốc khác nhau (tỷ lệ ≈ v1/v2); tối thiểu hóa RMS pixel theo τ | τ = 117.25 ms; độ dịch ở S1/S2 = 0.176 m / 0.089 m | Ước lượng τ và bù timestamp (hoặc deskew) | timing / tham số τ dùng khi đồng bộ |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? 

Chỉ quan sát được phép biến đổi tương đối giữa camera và LiDAR (điểm LiDAR chiếu lên ảnh). Lỗi trong ᴮT_L và ᴮT_C bị “gộp” vào cùng một ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L. Không có quan sát tuyệt đối độc lập để tách hai thành phần.

2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. 
S0 (đứng yên): v ≈ 0 → độ lệch vị trí ≈ 0 dù τ sai → cost gần như phẳng (RMS ≈ 0.85–0.88 px).
S2 (v ≈ 0.75 m/s): nhạy trung bình → đáy thoải.
S3 (quay 90°/s): vận tốc điểm rất lớn → cost cực kỳ nhạy với τ → đáy rất nhọn (RMS từ hàng trăm px xuống ≈ 1.2 px).
(Xem curves.S0 gần phẳng, curves.S3 hình chữ V sâu, và hình fig_cp5_cost.png.)

3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? 

Chỉ tìm được lệch extrinsics (θ, d). Không tìm được τ (vì cost phẳng).
Cần có đoạn chạy thẳng ở hai tốc độ khác nhau (S1 + S2) và đoạn quay (S3) để ước lượng τ và kiểm tra deskew.

4. Trong results/cp5_time.json, τ theo calib ban đầu (tau_initial_calib_ms) là 97.25 ms. Chênh lệch ban đầu trừ đã sửa (tau_delta_initial_minus_corrected_ms) là −20.0 ms.

Giải thích: Calib ban đầu lệch −20 ms so với giá trị đúng (117.25 ms). Sau khi sửa extrinsics, tối ưu τ cho giá trị mới chính xác hơn; delta âm nghĩa là τ ban đầu nhỏ hơn τ đúng 20 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
| --- | --- | --- | --- |
| B1 `camera.normalize` | Test chuẩn hóa pixel, backproject và ray cho kết quả sai; ví dụ pixel (720, 400) không ra tọa độ chuẩn hóa (0.1, 0.05) | Đọc nhầm tâm ảnh: lấy `cx` từ `K[1, 2]` và `cy` từ `K[0, 2]` | Dùng `cx = K[0, 2]`, `cy = K[1, 2]`; `x = (u − cx)/fx`, `y = (v − cy)/fy` |
| B2 `frames.chain` | `chain(A, B)` không bằng `A @ B`; chuỗi biến đổi cho vị trí sai | Vòng lặp nhân ma trận đảo thứ tự tích lũy, tạo `B @ A` thay vì `A @ B` | Nhân tích lũy từ trái sang phải: `out = out @ T`; trong tích, biến đổi bên phải được áp dụng trước |
| B3 `frames.R_B_from_C` | Điểm (1, 0.5, 10) trong {C} không đổi thành (10, −1, −0.5) trong {B} | Hàng thứ hai của ma trận quay dùng dấu `+1` thay vì `−1`, trái với `y_B = −x_C` | Dùng `R_B_from_C = [[0,0,1],[-1,0,0],[0,-1,0]]` |
| B4 `timing.camera_time` | Ghép theo lúc driver nhận ảnh làm điểm LiDAR lệch khi robot chuyển động | Dùng `t_recv` (trễ 30 ms) thay vì `t_meas` (thời điểm giữa phơi sáng) | Trả về `cam["t_meas"]` để ghép theo thời điểm đo |

## 6. Đối chiếu dự đoán

Đúng. Đứng yên vẫn lệch vì extrinsics (θ ≈ 1.37°, d ≈ 5.2 cm trước refine; sau refine d = 3.98 cm). RMS giảm từ 22.26 px → 0.048 px.
Đúng. Khi chạy xuất hiện thêm lệch theo hướng chuyển động do τ ≈ 117 ms.
Đúng. Lệch tịnh tiến d cho du ∝ 1/Z (nhìn rõ trên fig_cp4_du_vs_Z.png).
Đúng. Độ dịch tỷ lệ với vận tốc (dx_S1 / dx_S2 ≈ 1.97 ≈ v1/v2).
Đúng. S3 cho cost nhọn nhất và RMS trước sửa cực lớn (≈ 194 px).
Đúng. Encoder chỉ sai 0.42 m, IMU 26 m, giữ GNSS cuối 45 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.140 / 0.017 m (results/cp5_deskew.json).

Deskew sửa được gì, không sửa được gì:

Sửa được méo do chuyển động trong một vòng quét LiDAR (motion distortion) khi robot quay/tịnh tiến nhanh → tường thẳng trở lại.

Không sửa được lệch thời gian giữa camera và LiDAR (τ), cũng không sửa được lệch extrinsics tĩnh.

## 8. Giới hạn

Log mô phỏng khác robot thật ở các điểm chính:
Không có nhiễu đo thực tế, bias nhiệt, rung cơ học, phản xạ đa đường LiDAR, hay sai số đồng hồ phần cứng.
Timestamp hoàn hảo (jitter gần 0), không có trễ truyền tin biến thiên.
Môi trường lý tưởng (cọc/trường chính xác, không có vật chuyển động khác).
GNSS outage được mô phỏng hoàn toàn sạch.
Ảnh hưởng: Kết luận về độ lớn của θ, d, τ và hiệu quả deskew vẫn đúng về bản chất, nhưng trên robot thật cần thêm bộ lọc, ước lượng online và kiểm tra lặp lại vì nhiễu và trôi sẽ làm RMS sau sửa cao hơn và độ không chắc chắn lớn hơn.
