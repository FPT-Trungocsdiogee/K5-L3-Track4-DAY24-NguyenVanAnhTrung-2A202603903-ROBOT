# Báo cáo Day 24 · Robot

- Họ tên: Nguyễn Văn Anh Trung
- MSSV: 2A202603903
- Phiên bản Python: 3.15.2
- Commit khi chạy lại A, B, C và `diagnose`: `33a9e2d`, `solution_sha = c31c5f99dee5` (lời giải được commit ngay sau đó trong `2f425e2`)
- Commit chẩn đoán trước reveal: `2f425e2`. Lúc reveal, `HEAD` là `82e505a`, đã chứa chẩn đoán này
- Tổng hợp verifier (`verify.py --rerun`): **54/54 PASS**, 2 `WARN` về hiệu năng chẩn đoán (`diagnosis_accuracy`, `detection_delay`)
- Dữ liệu: [results.json](../../src/robot/results.json), [A.csv](../../src/robot/results/A.csv), [B.csv](../../src/robot/results/B.csv), [C.csv](../../src/robot/results/C.csv), [runs.csv](../../src/robot/results/runs.csv)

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

### Dự đoán

Ghi lúc 12:21:22 ngày 10/12/2026 (UTC+7), trước lần chạy lúc 12:22:51, `prediction_sha = b10f6f315b23`. Nguyên văn:

> Ở horizon 2, FDE thấp nhất thuộc về ctrv cho người đi kiểu cv, 2m cho ctrv, 0.5m cho walk_stop và 0.75m cho random_walk, vì người có thể thay đổi pose. sigma_a được chọn là 1. Luật predictive dừng sót nhiều và dừng thừa ít hơn worst_case. Độ phủ của nhóm cv_wrong thấp hơn 99.87% vì pose thay đổi liên tục

### Chọn `sigma_a` trên tuning

Tiêu chí: FDE trung bình của mô hình CV thấp nhất trên tuning (trung bình qua các kiểu người và horizon). Mỗi hàng là trung bình 4 seed.

| `sigma_a` | FDE CV (m) | HOTA | IDF1 | MOTA | MOTP (m) | IDSW |
|---:|---:|---:|---:|---:|---:|---:|
| 0,5 | 1,786 | 0,169 | 0,126 | 0,556 | 0,127 | 63,8 |
| 1,0 | 1,688 | 0,429 | 0,438 | 0,770 | 0,099 | 21,5 |
| **2,0** | **1,640** | 0,546 | 0,596 | 0,839 | 0,089 | 10,0 |
| 4,0 | 1,700 | 0,549 | 0,607 | 0,842 | 0,092 | 9,3 |

`sigma_a = 2,0` được chọn. Giá trị 4,0 có HOTA, IDF1 nhỉnh hơn một chút nhưng FDE cao hơn.

Kết quả eval (4 dòng): FDE CV 1,624 m (1,547–1,689), HOTA 0,514 (thấp nhất 0,480), IDF1 0,604 (thấp nhất 0,487), MOTA 0,835. Đối chiếu tay với ngưỡng verifier, FDE ≤ 2,248 m, HOTA ≥ 0,204 và IDF1 ≥ 0,207 đều đạt.

### Mô hình × horizon × kiểu chuyển động (eval)

Mỗi ô là **ADE (m) / FDE (m) / miss**, với miss là tỷ lệ FDE > 0,5 m. Giá trị là trung bình 4 seed, có trọng số theo số mẫu `n`. FDE thấp nhất mỗi hàng được in đậm.

| Kiểu người | Horizon | n | CV | CTRV | Đứng yên |
|---|---:|---:|---|---|---|
| cv | 1 s | 338 | 0,25 / **0,42** / 26 % | 0,26 / 0,45 / 33 % | 0,66 / 1,17 / 100 % |
| cv | 2 s | 338 | 0,47 / **0,97** / 64 % | 0,53 / 1,12 / 79 % | 1,21 / 2,24 / 100 % |
| cv | 3 s | 338 | 0,77 / **1,73** / 83 % | 0,88 / 1,98 / 92 % | 1,74 / 3,24 / 100 % |
| ctrv | 1 s | 442 | 0,33 / 0,65 / 76 % | 0,21 / **0,32** / 14 % | 0,76 / 1,34 / 100 % |
| ctrv | 2 s | 442 | 0,83 / 1,99 / 100 % | 0,34 / **0,57** / 49 % | 1,37 / 2,50 / 100 % |
| ctrv | 3 s | 442 | 1,55 / 3,88 / 100 % | 0,46 / **0,78** / 68 % | 1,92 / 3,40 / 100 % |
| walk_stop | 1 s | 336 | 0,28 / **0,48** / 38 % | 0,31 / 0,56 / 48 % | 0,47 / 0,79 / 65 % |
| walk_stop | 2 s | 336 | 0,55 / **1,14** / 79 % | 0,64 / 1,36 / 89 % | 0,82 / 1,47 / 76 % |
| walk_stop | 3 s | 336 | 0,90 / **1,98** / 93 % | 1,04 / 2,24 / 96 % | 1,15 / 2,10 / 88 % |
| random_walk | 1 s | 418 | 0,41 / **0,79** / 72 % | 0,41 / 0,80 / 71 % | 0,68 / 1,17 / 100 % |
| random_walk | 2 s | 418 | 0,92 / 2,00 / 92 % | 0,92 / **1,98** / 92 % | 1,18 / 2,06 / 100 % |
| random_walk | 3 s | 418 | 1,53 / 3,39 / 97 % | 1,50 / 3,21 / 96 % | 1,59 / **2,66** / 100 % |

### Nhận định về CV

- **Người đi đều và đi–dừng:** CV có FDE thấp nhất ở cả ba horizon. CTRV kém hơn, khả năng do tốc độ quay ước lượng từ lịch sử nhiễu làm cong dự đoán của người đi thẳng.
- **Người quay đều:** CTRV tốt hơn hẳn. Ở 3 s, FDE của CV là 3,88 m, gấp khoảng 5 lần CTRV (0,78 m), vì CV ngoại suy theo tiếp tuyến trong khi quỹ đạo tiếp tục cong. Ở horizon này CV còn kém cả mô hình đứng yên (3,40 m).
- **Người đi ngẫu nhiên:** CV và CTRV gần như nhau. Ở 3 s, mô hình đứng yên có FDE thấp nhất (2,66 m) nhưng ADE và miss vẫn kém hơn, vì hướng đi trong quá khứ ít giúp đoán điểm cuối.
- **Horizon:** sai số của mọi mô hình tăng theo horizon. Miss ở 3 s rất cao, trừ CTRV với người quay đều (68 %).

### So với bài đọc về người đi bộ

[Schöller và cộng sự](https://arxiv.org/abs/1903.07933) thử trên ETH/UCY, quan sát 3,2 s và dự đoán 4,8 s. Mô hình vận tốc không đổi, không lấy mẫu, đạt ADE/FDE trung bình 0,39/0,83 m và tốt hơn các mạng nơ-ron trong bảng khi so không lấy mẫu. Bài cũng nêu CV không đoán được cú rẽ gắt.

| Điểm so sánh | Bài đọc | Kết quả TN B |
|---|---|---|
| CV là baseline mạnh | Có, trên dữ liệu người thật | Chỉ đúng một phần: tốt nhất với `cv` và `walk_stop`, ngang CTRV với `random_walk` |
| Chuyển động rẽ | CV yếu khi rẽ gắt | Cùng chiều: CV yếu rõ rệt với người quay đều |
| Mô hình đối chứng | Mạng nơ-ron, hồi quy tuyến tính, gia tốc không đổi | Chỉ CTRV và đứng yên |

Không so trực tiếp được số mét: dữ liệu, horizon và đầu vào khác nhau (CV ở đây lấy trạng thái từ tracker trên detection LiDAR mô phỏng, còn bài đọc dùng hai vị trí cuối). World này cũng có một người quay đều liên tục, là trường hợp bất lợi cho CV. Kết quả không bác bỏ và cũng không kiểm chứng kết luận của bài trên dữ liệu thật.

### Hai luật dừng × hai mức C (eval, gộp 4 seed)

Nguy hiểm thật: khoảng cách người–robot dưới 0,5 m trong 2 s tới. Mẫu thiếu track được tính là **dừng** (bảo thủ) và vẫn nằm trong mẫu số.

| C (m) | Luật | Ngưỡng Sₚ (m) | Dừng sót / nguy hiểm | Dừng thừa / không nguy hiểm | Thiếu track / n |
|---:|---|---|---|---|---|
| 0,1 | worst_case | 1,59 | 15/58 (25,9 %) | 359/1734 (20,7 %) | 258/1792 |
| 0,1 | predictive | thay đổi theo track | 15/58 (25,9 %) | 325/1734 (18,7 %) | 258/1792 |
| 1,2 | worst_case | 2,69 | 6/58 (10,3 %) | 553/1734 (31,9 %) | 258/1792 |
| 1,2 | predictive | thay đổi theo track | 6/58 (10,3 %) | 499/1734 (28,8 %) | 258/1792 |

**Phân tích rủi ro:**

- `predictive` giảm 34 lần dừng thừa ở C = 0,1 m và 54 lần ở C = 1,2 m (khoảng 10 %). Tổng số dừng sót không đổi.
- Tổng bằng nhau không có nghĩa là an toàn như nhau. Ở C = 1,2 m, seed `8311811363147122791` có `predictive` sót 2 so với 1 của `worst_case`, còn seed `16211232301647184551` thì ngược lại (2 so với 3).
- Tăng C từ 0,1 lên 1,2 m giảm dừng sót từ 15 xuống 6, đổi lại dừng thừa tăng khoảng 54 %. Tác động này lớn hơn nhiều so với việc đổi luật.
- Cả bốn cấu hình đều còn dừng sót, nên không cấu hình nào đủ để coi là an toàn.
- Mẫu thiếu track chiếm 14,4 %. Vì luôn dừng, chúng không gây dừng sót nhưng đóng góp ít nhất 200 lần dừng thừa (258 mẫu trừ tối đa 58 mẫu nguy hiểm). Con số dừng sót/thừa phụ thuộc mạnh vào chính sách này.
- `worst_case` dễ giải thích và không dựa vào mô hình chuyển động. `predictive` ít can thiệp hơn nhưng phụ thuộc vào dự đoán CV và hiệp phương sai của tracker. Khi lấy ít lần can thiệp hơn, cần kiểm chứng thêm rằng phần dừng bị bỏ không rơi vào tình huống nguy hiểm.

### Độ phủ một phía 3σ (τ = 0,65 s, chỉ mẫu có track)

| Nhóm | n | Độ phủ | Chênh so với 99,87 % |
|---|---:|---:|---:|
| `cv_right` (người đi đều) | 338 | 98,52 % | −1,35 điểm % |
| `cv_wrong` (ba kiểu còn lại) | 1196 | 97,83 % | −2,04 điểm % |

Cả hai nhóm đều thấp hơn 99,87 %, tức tỷ lệ vượt chặn lớn hơn lý thuyết Gauss (khoảng 1,5 % và 2,2 % so với 0,13 %). Vì nhóm đi đều cũng thiếu, nguyên nhân không chỉ là sai mô hình chuyển động. Khả năng là hiệp phương sai của tracker lạc quan hoặc sai số không theo phân bố Gauss, nhưng TN B không tách được hai nguyên nhân này.

### Đối chiếu dự đoán

| Nội dung dự đoán (horizon 2 s) | Kết quả eval | Nhận xét |
|---|---|---|
| Người `cv`: CTRV có FDE thấp nhất | CV 0,97 m, CTRV 1,12 m | Sai |
| Người `ctrv`: FDE khoảng 2 m | Thấp nhất là CTRV, 0,57 m (CV là 1,99 m) | Sai nếu hiểu là FDE tốt nhất |
| `walk_stop`: khoảng 0,5 m | Thấp nhất là CV, 1,14 m | Sai, thực tế gấp hơn 2 lần |
| `random_walk`: khoảng 0,75 m | Thấp nhất là CTRV, 1,98 m | Sai, thực tế gấp hơn 2,5 lần |
| `sigma_a` được chọn là 1 | 2,0 | Sai |
| `predictive` dừng sót nhiều hơn | Tổng bằng nhau (15 và 6) | Không đúng ở mức tổng |
| `predictive` dừng thừa ít hơn | 325 so với 359; 499 so với 553 | Đúng |
| `cv_wrong` phủ dưới 99,87 % | 97,83 % | Đúng, nhưng `cv_right` cũng dưới |

## C · Chẩn đoán

### Dự đoán

Ghi lúc 12:38:03 ngày 10/12/2026 (UTC+7), trước lần chạy lúc 12:38:16, `prediction_sha = df9add12a01d`. Nguyên văn:

> Lỗi gyro_drift được phát hiện sớm nhất vì điểm yếu của IMU là dễ trôi, lỗi wheel_slip được phát hiện muộn nhất vì sai số do lỗi này thường nhỏ nhất. CUSUM có độ trễ thấp hơn với lỗi tăng dần và báo giả cao hơn. Tăng h từ 4 đến 5 làm giảm độ trễ nhưng tăng báo giả. Trên tuning, cấu hình có loss thấp nhất là cusum với h = 5

### Phương pháp và điều kiện

- Tín hiệu đầu vào: NIS beacon, residual bánh xe, residual gyro và residual thời gian. Mức nền lấy bằng median/MAD trong 10 s đầu.
- **NIS cửa sổ** (`window`): báo khi NIS trung bình 20 mẫu vượt `h`, rồi gán lỗi theo kênh residual lệch lớn nhất.
- **CUSUM**: tích lũy từng kênh residual với độ bù ν = 1,0; báo khi tổng vượt `h` và residual chuẩn hóa từ 3 trở lên.
- Lỗi trên tuning bắt đầu ở 25 s, mỗi lượt khoảng 60 s. `h` của hai phương pháp có thang đo khác nhau (NIS trung bình so với tổng tích lũy).
- `delay`: thời gian từ lúc lỗi bắt đầu đến báo động đúng loại (s). Không phát hiện được thì tính đến hết lượt và đánh dấu `delay_censored`.
- `loss = delay + 30·(chẩn đoán sai) + 10·(số lần báo giả)`.

### So sánh trên tuning

| Cấu hình | Trễ TB, 3 lượt có lỗi (s) | Không phát hiện (`delay_censored`) | Báo giả TB (lần/phút) | Chẩn đoán đúng | loss TB |
|---|---:|---:|---:|---:|---:|
| **window, h = 4** | 35,00 | 3/3 | 0,00 | 1/4 | **48,75** |
| window, h = 5 | 35,00 | 3/3 | 0,00 | 1/4 | 48,75 |
| cusum, h = 4 | 0,99 | 0/3 | 17,45 | 0/4 | 128,24 |
| cusum, h = 5 | 0,99 | 0/3 | 16,25 | 0/4 | 123,24 |

Chi tiết từng lượt (chẩn đoán @ thời điểm báo đầu tiên):

| Lỗi thật | window h=4 | window h=5 | cusum h=4 | cusum h=5 |
|---|---|---|---|---|
| Không lỗi | none | none | wheel_slip @ 10,8 s | wheel_slip @ 10,8 s |
| wheel_slip | none | none | wheel_slip @ 12,4 s | gyro_drift @ 12,5 s |
| gyro_drift | none | none | gyro_drift @ 13,7 s | gyro_drift @ 13,7 s |
| lidar_jump | gyro_drift @ 29,5 s | none | wheel_slip @ 10,4 s | wheel_slip @ 13,2 s |

Cấu hình chốt: **`window`, `h = 4`**. Hai mức `h` của `window` bằng nhau về loss, nên `h = 4` được chọn theo thứ tự cấu hình, không phải vì tốt hơn.

### Nhận xét

- **Cả hai phương pháp đều yếu trên tuning.** `window` chỉ đúng lượt không lỗi. `cusum` không đúng lượt nào.
- **Độ trễ thấp của CUSUM không đáng tin.** Báo động đầu tiên ở cả bốn lượt xảy ra lúc 10–14 s, trước khi lỗi bắt đầu (25 s). CUSUM báo bật/tắt nhiều lần, nên dễ có một lần rơi ngay sau 25 s và được tính là phát hiện (trễ 0,11–2,70 s).
- **Khả năng gây báo giả của CUSUM:** báo động xuất hiện ngay sau cửa sổ nền 10 s. Residual bánh xe tính trên các đoạn 1 s chồng nhau nên tương quan theo thời gian, trái với giả định mẫu độc lập. Mức nền ước lượng từ 10 s đầu cũng có thể quá hẹp. TN C chưa tách riêng được hai nguyên nhân.
- **`window` bỏ sót:** NIS bình thường khoảng 2 (xem TN A), nên trung bình 20 mẫu hiếm khi vượt 4. Khả năng EKF được beacon hiệu chỉnh liên tục nên trôi chậm không làm NIS tăng đủ.
- **Chọn theo loss ưu tiên im lặng:** `window` thắng chủ yếu vì không báo giả, không phải vì phát hiện được lỗi.

### Đối chiếu dự đoán (tuning)

| Nội dung dự đoán | Kết quả | Nhận xét |
|---|---|---|
| `gyro_drift` phát hiện sớm nhất, `wheel_slip` muộn nhất | CUSUM h=4: wheel 0,11 s, lidar 0,15 s, gyro 2,70 s. `window`: không phát hiện lỗi nào | Không được dữ liệu ủng hộ; gyro lại chậm nhất ở CUSUM |
| CUSUM trễ thấp hơn và báo giả cao hơn | 0,99 so với 35,00 s; 16–17 so với 0 lần/phút | Đúng về con số, nhưng độ trễ bị ảnh hưởng bởi báo giả |
| Tăng `h` từ 4 lên 5 giảm trễ, tăng báo giả | Trễ không đổi; CUSUM báo giả giảm 17,45 → 16,25 | Sai. Tăng ngưỡng làm khó báo hơn |
| loss thấp nhất là `cusum`, h = 5 | `window`, h = 4 (48,75 so với 123,24) | Sai |

### Chẩn đoán eval và đối chiếu sau reveal (`window`, h = 4)

Thời điểm ngày 10/12/2026 (UTC+7): `diagnose` lúc 12:46:43, commit `2f425e2` lúc 12:48:21, `reveal` lúc 12:49:58. Chẩn đoán không thay đổi sau reveal.

| Seed eval | Chẩn đoán | Báo lúc (s) | Lỗi thật | Bắt đầu (s) | Đúng loại | `delay` (s) | loss |
|---|---|---:|---|---:|---|---:|---:|
| `15221784182121246935` | wheel_slip | 44,12 | lidar_jump (+150 ms) | 32,43 | Sai | 27,57 (censored) | 57,57 |
| `8311811363147122791` | wheel_slip | 42,73 | lidar_jump (+150 ms) | 32,31 | Sai | 27,69 (censored) | 57,69 |
| `16211232301647184551` | none | – | wheel_slip (hệ số 1,089) | 31,93 | Sai | 28,07 (censored) | 58,07 |
| `4099939764483659370` | none | – | gyro_drift (tối đa 0,03 rad/s, tăng trong 20 s) | 25,97 | Sai | 34,03 (censored) | 64,03 |

| Metric eval | Kết quả | Ngưỡng verifier | Trạng thái |
|---|---:|---|---|
| Chẩn đoán đúng | 0/4 | ≥ 0,400 | `WARN` |
| Trễ phát hiện lớn nhất (s) | 34,03 | ≤ 19,477 | `WARN` |
| Báo giả (lần/phút) | 0,00 | ≤ 4,006 | PASS |

### Nhận xét sau reveal

- **Bộ phát hiện thất bại trên eval:** 0/4 đúng, cả 4 lượt `delay_censored`. Giá trị `delay` ở đây là thời gian từ lúc lỗi bắt đầu đến hết lượt 60 s, không phải độ trễ phát hiện thật.
- **Hai lượt `lidar_jump` có báo động nhưng sai loại.** Báo động đến sau khi lỗi bắt đầu 11,69 s và 10,42 s, nhưng bị gán thành `wheel_slip`.
- **Nguyên nhân phân loại sai `lidar_jump`:** residual thời gian chỉ khác 0 tại đúng một mẫu (scan có bước nhảy). `window` chỉ gán `lidar_jump` khi NIS trung bình đã vượt ngưỡng ngay tại mẫu đó, trong khi trung bình 20 mẫu cần thời gian mới tăng. Đến lúc NIS vượt ngưỡng, kênh lệch lớn nhất là kênh khác.
- **`wheel_slip` và `gyro_drift` không được báo.** Khả năng sai lệch ở mức này (hệ số 1,089 và trôi tăng dần) được beacon hiệu chỉnh, nên NIS trung bình không vượt 4.
- **Báo giả bằng 0 không phải điểm mạnh** khi đi kèm 0/4 chẩn đoán đúng.
- **Tuning đã cảnh báo trước:** `window` bỏ sót cả 3 lượt có lỗi, và eval cho kết quả cùng chiều. Cấu hình được giữ nguyên, không chỉnh theo nhãn eval.
- **Hướng sửa, chưa kiểm chứng:** xử lý residual thời gian thành một phép thử riêng không phụ thuộc NIS, và hạ ngưỡng NIS cửa sổ dựa trên tuning. Mọi thay đổi như vậy cần đánh giá trên seed mới vì nhãn eval hiện đã mở.

Về dự đoán C: eval không phát hiện đúng lỗi nào, nên không xếp hạng được dạng lỗi nào sớm hay muộn. CUSUM không chạy trên eval, nên các so sánh CUSUM chỉ dựa trên tuning.

## Giới hạn và tái lập

### Giới hạn

- Kết luận chỉ áp dụng cho world mô phỏng 2D này, offset không đổi trong 0–200 ms.
- Mỗi tập chỉ có 4 seed. Trên tuning, mỗi seed gắn với một dạng lỗi, nên không tách được ảnh hưởng của seed và của lỗi.
- `lidar_jump` cộng thêm 150 ms từ giữa lượt, trong khi `compensated` dùng một offset duy nhất cho cả lượt.
- ATE, NIS, NEES tổng hợp trên cả lượt, không tách đoạn thẳng và đoạn quay.
- Mức NEES trong dải thấp nhất trên eval là 0,488, tức có lượt mà hiệp phương sai kém nhất quán dù ATE đạt.
- TN B chỉ chấm dự đoán trên track ghép được trong 0,5 m, lấy mẫu mỗi 5 scan, nên bỏ qua các trường hợp khó nhất. Tập mẫu cũng đổi theo `sigma_a`, ảnh hưởng đến tiêu chí chọn theo FDE.
- Số mẫu nguy hiểm trên eval chỉ là 58 và các mẫu liên tiếp tương quan với nhau, nên chênh lệch vài lần dừng sót chưa đủ để kết luận.
- Hai luật dừng là bản rút gọn để học, không phải chứng nhận an toàn.
- TN C chỉ có một lượt tuning cho mỗi dạng lỗi và hai mức `h`. Bộ phát hiện hiện tại chưa dùng được: `window` bỏ sót hoặc gán sai loại (0/4 trên eval), `cusum` báo giả liên tục trên tuning.
- Lỗi mô phỏng được nén thời gian (một lượt khoảng 60 s), nên độ trễ không suy ra được cho hệ thật.

### Tái lập

Chạy từ `src/robot/`:

```powershell
python run_all.py all --mssv 2A202603903      # chạy lại A–C và diagnose
git add robot_lab/solution.py results.json results/
git commit -m "docs: record diagnosis before reveal"
python run_all.py reveal --mssv 2A202603903
python verify.py --mssv 2A202603903 --rerun
```

Các lệnh trên ghi lại trình tự đã chạy. Sau reveal không chạy lại `all` hoặc `diagnose`; để kiểm tra chỉ cần `verify.py --rerun`.

- Dự đoán A, B, C không ghi lại được sau khi đã có kết quả.
- Nhật ký: `predict A`, `B`, `C` ok; A, B, C chạy hai lần (lần 2 qua `all`); `diagnose` và `reveal` ok, mỗi lệnh một lần.
- Lần 1 của TN A, B dùng `solution_sha = db9776beabd1`. Lần 2 chạy cả ba với cùng `c31c5f99dee5`, và các số liệu trong báo cáo khớp lần 2.
- Kiểm thử `python -m pytest -q tests`: 56 passed, 1 skipped.
- Verifier: 54/54 mục PASS, gồm chạy lại TN A, B, C và `diagnose` với dung sai 0,0001. Hai `WARN`: `diagnosis_accuracy` 0,000 và `detection_delay` 34,03 s; kết quả được giữ nguyên và giải thích ở mục C.
- Bonus: không đăng ký.

## Sử dụng AI

Claude Code được dùng để tổng hợp số liệu từ `results.json` và các tệp CSV, đọc bài tham khảo và soạn nội dung báo cáo.
Github Copilot dùng để gợi ý code trong `solution.py`
