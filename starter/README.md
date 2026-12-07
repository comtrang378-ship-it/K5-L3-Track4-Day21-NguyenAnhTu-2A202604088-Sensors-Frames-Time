# Hướng dẫn đọc mã CP1–CP5

Tài liệu này giải thích các hàm trong `starter/` theo luồng xử lý của lab. Đơn vị thời gian trong các hàm cảm biến và CP5 là giây, trừ nơi tên biến ghi rõ `ms`.

## Bức tranh chung

Lab đi theo chuỗi sau:

1. **CP1 – đọc luồng cảm biến:** tính tần số, phát hiện mất mẫu, độ cũ của mẫu và mức trôi khi tích phân IMU.
2. **CP2 – camera:** đổi qua lại giữa điểm 3D trong hệ camera `{C}` và pixel.
3. **CP3 – hệ tọa độ:** xây dựng và ghép ma trận biến đổi giữa LiDAR `{L}`, thân robot `{B}`, thế giới `{W}` và camera `{C}`.
4. **CP4 – hiệu chuẩn tĩnh:** dùng cọc khi robot đứng yên để tách gần đúng lệch xoay và lệch tịnh tiến, sau đó hiệu chỉnh extrinsics.
5. **CP5 – thời gian và chuyển động:** đưa điểm LiDAR về đúng thời điểm ảnh, ước lượng độ trễ `tau`, và deskew các điểm trong một vòng quét.

## CP1 — `sensors.py`

Các timestamp đầu vào tính bằng giây.

### `stream_stats(t)`

Nhận timestamp tăng dần của một luồng. Tính chu kỳ lấy mẫu trung vị `period`, rồi suy ra tần số `1 / period`. Jitter là phân vị 95 của độ lệch tuyệt đối giữa từng chu kỳ và chu kỳ trung vị. Một khoảng được tính là mất mẫu khi `dt > 1.5 * period`.

Trả về số mẫu, tần số Hz, chu kỳ ms, jitter ms và các khoảng mất mẫu dưới dạng `[thời_điểm_đầu, độ_dài]`. Hàm báo lỗi nếu có ít hơn hai timestamp, giá trị không hữu hạn hoặc thời gian không tăng.

### `sample_age(t_stream, t_query)`

Với mỗi thời điểm truy vấn, tìm mẫu mới nhất có timestamp không muộn hơn truy vấn bằng `searchsorted`. Độ cũ là `t_query - t_mẫu`. Trả `NaN` nếu chưa có mẫu nào trước thời điểm đó. Kết quả giữ nguyên hình dạng của `t_query`.

### `integrate_gyro(t, w)`

Tích phân tốc độ góc `w` theo thời gian bằng quy tắc hình thang. Góc ban đầu bằng 0; mỗi bước cộng trung bình hai tốc độ góc kề nhau nhân với `dt`.

### `dead_reckon(t, a, v0=0, p0=0)`

Tích phân gia tốc hai lần: trước hết lấy vận tốc bắt đầu từ `v0`, sau đó tích phân vận tốc để lấy vị trí bắt đầu từ `p0`. Cả hai bước dùng quy tắc hình thang. Nếu gia tốc có bias không đổi, sai số vị trí tăng gần theo bình phương thời gian.

### Hàm báo cáo có sẵn

- `outage_report(outage)` so sánh sai số cuối của vị trí suy từ IMU, encoder và giữ nguyên GNSS cuối trong lúc mất tín hiệu.
- `drift_report(imu, t0, t1)` tích phân gyro trong cửa sổ đứng yên để ước lượng bias và độ trôi yaw.

## CP2 — `camera.py`

Camera dùng hệ optical `{C}`: trục x sang phải, y hướng xuống, z hướng ra trước. Ma trận nội tại có `fx`, `fy`, `cx`, `cy` lần lượt ở `K[0,0]`, `K[1,1]`, `K[0,2]`, `K[1,2]`.

### `normalize(K, uv)`

Đổi pixel thành tọa độ ảnh chuẩn hóa: `x = (u-cx)/fx`, `y = (v-cy)/fy`. Tọa độ này chưa có độ sâu, nên chỉ xác định hướng nhìn.

### `project(K, P_C)`

Chiếu mỗi điểm `(X,Y,Z)` lên ảnh bằng `u=fx*X/Z+cx`, `v=fy*Y/Z+cy`. Chỉ điểm có `Z > 0` được đánh dấu hợp lệ; điểm phía sau hoặc trên mặt phẳng camera có pixel `NaN`.

### `backproject(K, uv, Z)`

Đảo phép chiếu khi đã biết độ sâu: chuẩn hóa pixel rồi nhân tọa độ x,y với `Z`, trả điểm `(X,Y,Z)` trong `{C}`. `Z` có thể là một số dùng chung hoặc một giá trị cho mỗi pixel.

### `ray(K, uv)`

Tạo vector `(x,y,1)` từ pixel đã chuẩn hóa, rồi chuẩn hóa độ dài thành 1. Đây là tia đơn vị từ tâm camera qua pixel.

### `depth_from_ground(K, v, h)`

Ước lượng độ sâu của điểm nằm trên mặt đất phẳng, với camera cao `h`: `Z = fy*h/(v-cy)`. Nếu `v <= cy` thì điểm ở hoặc phía trên đường chân trời và hàm trả `NaN`.

### `reprojection_rmse(uv, uv_hat)`

Tính căn bậc hai của trung bình bình phương sai số Euclid giữa pixel đo và pixel dự đoán. Cặp có `NaN` bị bỏ qua; nếu không còn cặp hợp lệ thì trả `NaN`.

### Hàm tiện ích có sẵn

- `height_px(f, H, Z)` tính chiều cao ảnh theo mô hình lỗ kim: `f*H/Z`.
- `distort(xy, k1, k2)` áp biến dạng xuyên tâm lên tọa độ chuẩn hóa.

## CP3 — `frames.py`

Ký hiệu `T_A_B` là ma trận đưa điểm từ hệ `{B}` sang `{A}`: `p_A = R*p_B + t`. Với tích `T_W_B @ T_B_L`, phép biến đổi bên phải được áp dụng trước.

### `make_T(R, t)`

Ghép ma trận quay `R` kích thước 3×3 và vector tịnh tiến `t` thành ma trận đồng nhất 4×4.

### `rot_z(psi)`

Tạo ma trận quay quanh trục z một góc `psi` radian.

### `inv_T(T)`

Nghịch đảo biến đổi cứng bằng công thức đóng: quay nghịch đảo là `R.T`, tịnh tiến nghịch đảo là `-R.T @ t`. Hàm không gọi nghịch đảo ma trận tổng quát.

### `lidar_to_camera_T(T_B_L, T_B_C)`

Tạo phép biến đổi từ LiDAR sang camera: `T_C_L = inverse(T_B_C) @ T_B_L`. Hàm dựa vào `chain` để ghép theo thứ tự đúng.

### Hàm tiện ích có sẵn

- `chain(*Ts)` nhân các ma trận theo đúng thứ tự đối số: `chain(A, B, C) = A @ B @ C`.
- `transform(T, P)` áp biến đổi lên một hoặc nhiều điểm dạng `(N,3)`.
- `R_B_from_C()` đổi trục camera optical sang thân robot theo `x_B=z_C`, `y_B=-x_C`, `z_B=-y_C`.

## CP4 — `extrinsics.py`

CP4 dùng đoạn `S0`, khi robot đứng yên. Vì không có chuyển động tương đối giữa các lần đo, sai lệch pixel trong đoạn này chủ yếu phản ánh extrinsics, không phải độ trễ thời gian.

### `pole_residuals(log, calib, segment="S0")`

1. Lấy tâm cọc LiDAR do `lib.poles.scan_centers` fit, chỉ giữ vòng quét có `scan_stamp` trong đoạn đã chọn, rồi lấy tâm trung bình theo `pole_id`.
2. Lấy các phát hiện camera có `t_meas` trong cùng đoạn và lấy pixel trung bình theo cọc.
3. Chỉ giữ cọc xuất hiện ở cả hai cảm biến; đổi tâm LiDAR từ `{L}` sang `{C}` rồi chiếu lên ảnh.

Trả các ID cọc, độ sâu `Z`, độ lệch `du` và `dv` (pixel chiếu từ LiDAR trừ pixel camera), cùng tâm `c_L` và pixel camera trung bình. Cọc có độ sâu gần khác nhau giúp phân biệt thành phần xoay và tịnh tiến.

### `classify_offset(Z, du, f)`

Fit mô hình `du = a + b/Z` bằng bình phương tối thiểu. Thành phần gần hằng `a` biểu diễn lệch xoay; thành phần `b/Z` biểu diễn lệch tịnh tiến ngang. Quy đổi theo `theta = atan(a/f)` và `d = b/f`; `kind` phân loại xoay, tịnh tiến hoặc cả hai theo ngưỡng của lab.

### `refine_extrinsics(log, calib, init=None, span_deg=0.3, span_m=0.03)`

Nếu chưa truyền tâm lưới `init`, hàm gọi `pole_residuals` và `classify_offset`. Sau đó quét lưới thô 31×31 quanh góc `theta` và dịch `d` ban đầu, rồi lưới mịn 31×31 với bước nhỏ hơn 10 lần. Mỗi ứng viên cập nhật `T_B_L` theo quy ước của lab, chiếu lại các tâm LiDAR và chấm RMS pixel so với camera.

Trả calib mới và các giá trị ước lượng cùng RMS trước/sau. Hàm tạo ma trận mới, không sửa trực tiếp `calib` đầu vào.

## CP5 — `timing.py`

Mỗi điểm LiDAR trong vòng quét được đo tại `scan_stamp - tau + t_rel`. Camera được ghép theo `t_meas`, tức thời điểm giữa phơi sáng. Odometry cung cấp pose `{B}` trong `{W}`.

### `interp_pose(t_query, odom)` và `ExtrapolationError`

Nội suy tuyến tính x,y và yaw tại các thời điểm truy vấn. Trước khi nội suy, yaw được `unwrap` để tránh bước nhảy giữa `+pi` và `-pi`. Hàm không ngoại suy: truy vấn nằm ngoài khoảng odometry sẽ ném `ExtrapolationError`.

### `project_center_at_camera_time(c_L, t_point, t_cam, calib, odom)`

Đưa tâm cọc theo chuỗi `{L}(t_point) → {B} → {W}(t_point) → {B}(t_cam) → {C} → pixel`. Nhờ vậy, điểm được so sánh với ảnh tại cùng thời điểm thay vì nhầm vị trí robot ở hai thời điểm khác nhau.

### `camera_time(cam)` và `pair_frames(log, calib, segment)`

- `camera_time` trả `t_meas`.
- `pair_frames` ghép mỗi phát hiện camera với tâm cùng cọc ở vòng quét có thời điểm gần nhất, giới hạn khoảng cách thời gian ghép, rồi cache kết quả trong `log.cache`.

### `tau_cost(log, calib, tau, segment)`

Với một `tau`, đưa các tâm LiDAR đã ghép về thời điểm camera, tính RMS sai số pixel và trả thêm số cặp hợp lệ. Đây là hàm chấm một giả thuyết độ trễ.

### `estimate_tau(log, calib, grid_ms=None, segments=("S1", "S2", "S3"))`

Tính cost trên lưới `tau` (mặc định từ −50 đến 250 ms, bước 2 ms), gộp sai số các đoạn theo số cặp, rồi tìm nghiệm tốt nhất. Sau đó quét mịn ±3 ms với bước 0.25 ms. Trả `tau` theo giây và các đường cost trên lưới thô để vẽ/đối chiếu.

S0 không được dùng mặc định để ước lượng `tau`, vì đứng yên làm cho sai thời gian khó quan sát. Đoạn quay S3 thường nhạy với `tau` nhất.

### `world_shift(log, calib, tau)`

Đưa các tâm cọc LiDAR về tọa độ thế giới bằng pose odometry tại thời điểm đo. So sánh vị trí trung bình các cọc chung giữa S0 với S1/S2, tính tốc độ trung bình và tỷ lệ độ dịch. Kết quả giúp kiểm tra độ dịch có tỷ lệ với vận tốc hay không.

### `deskew_scan(points_L, t_rel, t0, calib, odom)`

Mỗi điểm trong một vòng quét có thời điểm riêng `t0+t_rel`. Hàm đổi từng điểm `{L} → {B} → {W}` tại thời điểm đó, rồi đổi ngược về `{B}` ở mốc `t0`. Đây là deskew trong phạm vi một vòng quét.

### Hàm tiện ích có sẵn

- `lib_rot_z_batch(yaw)` tạo nhiều ma trận quay quanh z cùng lúc.
- `deskew_report(log, calib, tau, segment="S3")` so sánh RMS độ thẳng của tường trước và sau deskew qua các vòng quét.

## Cách đọc kết quả khi debug

- Nếu pixel và tia camera sai, kiểm tra `K`, `normalize` và thứ tự đối số của `project`.
- Nếu điểm đổi hệ bị sai, kiểm tra ý nghĩa chỉ số của `T_A_B` và thứ tự nhân trong `chain`.
- Nếu lệch đã có khi đứng yên, xem CP4; nếu lệch tăng theo chuyển động, xem `tau` và timestamp.
- Nếu tường méo trong lúc robot quay nhưng vị trí thế giới vẫn đúng, so `deskew_report` trước/sau.
