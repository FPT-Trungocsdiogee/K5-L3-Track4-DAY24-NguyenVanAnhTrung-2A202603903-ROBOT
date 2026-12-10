# Báo cáo Day 24 · Robot

- Họ tên: Nguyễn Văn Anh Trung
- MSSV: 2A202603903
- Phiên bản Python: 3.15.2
- Commit chạy TN A: `3eb4646`, kèm thay đổi `solution.py` chưa commit (`solution_sha = db9776beabd1`)
- Commit trước reveal: chưa có (chưa chạy TN C và `diagnose`)
- Tổng hợp verifier: chưa chạy `verify.py` (cần hoàn tất đến bước reveal)
- Dữ liệu: [results.json](../../src/robot/results.json), [A.csv](../../src/robot/results/A.csv), [runs.csv](../../src/robot/results/runs.csv)

## A · Offset thời gian

### Dự đoán

Ghi lúc 12:06:56 ngày 10/12/2026 (UTC+7), trước lần chạy lúc 12:08:31, `prediction_sha = 6bc8045c3dbe`. Nguyên văn:

> ATE của chế độ interpolated sẽ tăng vì khoảng cách giữa người và robot thay đổi liên tục. Ở offset 50ms, ATE khoảng 0.5m so với 0.5m của mode khác, nis_in_band giảm. Sai lệch rõ nhất là khi robot quay

### Cơ chế và điều kiện

Scan LiDAR mang dấu thời gian trễ Δt so với lúc chụp. Nếu EKF dùng số đo tại dấu thời gian đó, nó so số đo cũ với pose mới hơn, nên sinh sai lệch phụ thuộc vào chuyển động của robot.

| Chế độ | Thời điểm gán cho scan |
|---|---|
| `nearest` | Mốc odometry gần dấu thời gian nhất, không trừ offset |
| `interpolated` | Đúng dấu thời gian, chia gia số odometry, không trừ offset |
| `compensated` | Dấu thời gian trừ offset ước lượng |

Điều kiện: world 2D NumPy, mỗi lượt khoảng 60 s, offset 0; 0,05; 0,10; 0,15; 0,20 s, 4 seed tuning (mỗi seed một điều kiện: sạch, `wheel_slip`, `gyro_drift`, `lidar_jump`, lỗi bắt đầu ở 25 s) và 4 seed eval (lỗi ẩn).

### Metric

- `ate`: RMSE sai số vị trí trên cả lượt (m), thấp hơn là tốt hơn.
- `nis_in_band`, `nees_in_band`: tỷ lệ NIS, NEES nằm trong dải χ² 95 %.
- `dropped`: số scan bị bỏ mỗi lượt.

### Chọn cấu hình trên tuning

Tiêu chí: ATE trung bình thấp nhất trên tuning. Mỗi hàng dưới là trung bình 20 lượt (4 seed × 5 offset).

| Chế độ | Gyro | ATE (m) | NIS trong dải | NEES trong dải | Scan bỏ |
|---|---|---:|---:|---:|---:|
| **compensated** | **có** | **0,02818** | 0,948 | 0,776 | 0,70 |
| compensated | không | 0,02830 | 0,944 | 0,777 | 0,70 |
| nearest | không | 0,06218 | 0,934 | 0,335 | 0,00 |
| nearest | có | 0,06220 | 0,936 | 0,342 | 0,00 |
| interpolated | không | 0,06287 | 0,934 | 0,330 | 1,75 |
| interpolated | có | 0,06289 | 0,935 | 0,337 | 1,75 |

Cấu hình được chọn: `compensated`, `use_gyro = true`. Phần cải thiện đến từ bù offset (ATE giảm khoảng 55 %). Bật hay tắt gyro chỉ chênh khoảng 0,0001 m trong cùng chế độ, nên dữ liệu này không cho thấy gyro có lợi ích rõ rệt.

### Theo offset trên tuning (gyro bật, trung bình 4 seed)

| Offset (s) | ATE nearest (m) | ATE interpolated (m) | ATE compensated (m) | NIS trong dải, interp. / comp. | NEES trong dải, interp. / comp. |
|---:|---:|---:|---:|---|---|
| 0,00 | 0,0272 | 0,0279 | 0,0289 | 0,947 / 0,948 | 0,778 / 0,770 |
| 0,05 | 0,0381 | 0,0387 | 0,0279 | 0,941 / 0,949 | 0,649 / 0,775 |
| 0,10 | 0,0594 | 0,0596 | 0,0284 | 0,937 / 0,948 | 0,220 / 0,775 |
| 0,15 | 0,0804 | 0,0824 | 0,0284 | 0,928 / 0,948 | 0,032 / 0,775 |
| 0,20 | 0,1058 | 0,1059 | 0,0274 | 0,922 / 0,947 | 0,004 / 0,783 |

- Khi không bù, ATE tăng dần theo offset. Ở offset từ 0,05 s trở lên, `compensated` có ATE thấp hơn `interpolated` trên cả 4/4 seed.
- Ở offset 0, `compensated` kém hơn nhẹ trên cả 4/4 seed. Offset ước lượng lúc này không luôn bằng 0 (0–20 ms).
- `nearest` và `interpolated` gần trùng nhau vì cả hai đều không trừ offset. Odometry chạy 50 Hz nên làm tròn về mốc gần nhất chỉ lệch tối đa khoảng 10 ms.
- Sai số ước lượng offset lớn nhất là 30 ms trên toàn bộ các lượt `compensated`.

### Kết quả eval (`compensated`, gyro bật, 20 dòng)

| Offset (s) | Offset ước lượng TB (s) | ATE TB (m) | NIS trong dải TB | NEES trong dải TB | Scan bỏ TB |
|---:|---:|---:|---:|---:|---:|
| 0,00 | 0,0150 | 0,0327 | 0,952 | 0,718 | 1,0 |
| 0,05 | 0,0525 | 0,0315 | 0,952 | 0,725 | 1,5 |
| 0,10 | 0,1025 | 0,0314 | 0,951 | 0,714 | 1,5 |
| 0,15 | 0,1500 | 0,0320 | 0,951 | 0,716 | 1,5 |
| 0,20 | 0,1925 | 0,0351 | 0,951 | 0,731 | 1,5 |

Trên cả 20 dòng: ATE trung bình 0,0326 m (0,0153–0,0529), NIS trong dải thấp nhất 0,946, NEES trong dải thấp nhất 0,488. Đối chiếu tay với ngưỡng verifier, ba chỉ số đều đạt (ATE ≤ 0,093 m; NIS ≥ 0,743; NEES ≥ 0,211). Eval chỉ chạy cấu hình đã chốt, nên không so sánh được ba chế độ trên eval.

### Phép tính minh họa

Lấy một hàng trong `A.csv`: seed eval `15221784182121246935`, offset Δt = 0,10 s, offset ước lượng 0,12 s, ATE 0,047 m.

Giả định để minh họa: v = 0,5 m/s (tốc độ tiến danh định của robot), ω = 0,4 rad/s, beacon cách r = 3 m.

| Trường hợp | Do tịnh tiến, v·Δt | Do quay, ω·Δt·r |
|---|---:|---:|
| Không bù, Δt = 0,10 s | 0,050 m | 0,120 m |
| Không bù, Δt = 0,20 s | 0,100 m | 0,240 m |
| Sau bù, còn dư Δt = 0,02 s | 0,010 m | 0,024 m |

Với các giả định này, thành phần do quay lớn gấp 2,4 lần thành phần do tịnh tiến (tỷ số ω·r/v), nên đoạn quay nhạy hơn với offset. Đây là độ lệch vị trí beacon nhìn từ robot tại một thời điểm, không phải ATE, nên không so trực tiếp hai con số. CSV xác nhận xu hướng chung (ATE tăng theo Δt khi không bù) nhưng chỉ tổng hợp trên cả lượt, nên chưa kiểm chứng được riêng đoạn quay.

### Đối chiếu dự đoán

| Nội dung dự đoán | Kết quả trên tuning (gyro bật) | Nhận xét |
|---|---|---|
| ATE của `interpolated` tăng | 0,028 → 0,106 m khi offset tăng từ 0 đến 0,20 s | Đúng về xu hướng khi offset tăng |
| ATE khoảng 0,5 m ở offset 50 ms, so với 0,5 m của chế độ khác | `interpolated` 0,039 m, `compensated` 0,028 m, `nearest` 0,038 m | Sai độ lớn (hơn 10 lần). Hai con số 0,5 m trong dự đoán cũng không thể hiện chênh lệch giữa các chế độ |
| `nis_in_band` giảm | `interpolated`: 0,947 → 0,941 ở 50 ms, → 0,922 ở 200 ms | Đúng chiều nhưng mức giảm nhỏ. NEES trong dải giảm mạnh hơn nhiều (0,778 → 0,004) |
| Nguyên nhân là khoảng cách người–robot thay đổi | TN A định vị bằng beacon cố định, không dùng detection người | Cơ chế nêu sai. Nguyên nhân là pose robot thay đổi trong khoảng Δt |
| Sai lệch rõ nhất khi robot quay | CSV không tách theo đoạn chuyển động | Phép tính ủng hộ, chưa có số liệu đo trực tiếp |

## B · Quỹ đạo và quyết định

Chưa chạy. Chưa có dự đoán B và `results/B.csv`.

## C · Chẩn đoán

Chưa chạy. Chưa có dự đoán C, `results/C.csv`, chẩn đoán trước reveal và kết quả reveal.

## Giới hạn và tái lập

### Giới hạn

- Kết luận chỉ áp dụng cho world mô phỏng 2D này, offset không đổi trong 0–200 ms.
- Mỗi tập chỉ có 4 seed. Trên tuning, mỗi seed gắn với một dạng lỗi, nên không tách được ảnh hưởng của seed và của lỗi.
- `lidar_jump` cộng thêm 150 ms từ giữa lượt, trong khi `compensated` dùng một offset duy nhất cho cả lượt.
- ATE, NIS, NEES tổng hợp trên cả lượt, không tách đoạn thẳng và đoạn quay.
- Mức NEES trong dải thấp nhất trên eval là 0,488, tức có lượt mà hiệp phương sai kém nhất quán dù ATE đạt.

### Tái lập

Chạy từ `src/robot/`:

```powershell
python run_all.py A --mssv 2A202603903
python verify.py --mssv 2A202603903 --rerun   # sau reveal
```

- Dự đoán A không ghi lại được sau khi đã có kết quả.
- Nhật ký: `predict A` ok, `A` ok (lần 1).
- Kiểm thử `python -m pytest -q tests`: 56 passed, 1 skipped.
- Verifier: chưa chạy.
- Bonus: chưa ghi nhận bằng chứng.
