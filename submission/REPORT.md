# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do lệch hệ tọa độ cảm biến (Sensor Frame Misalignment), cụ thể là sai số ngoại tại (Extrinsic Calibration) giữa LiDAR và camera. Khi đó, vị trí hoặc góc đặt cảm biến trong hệ tọa độ robot chưa được hiệu chuẩn chính xác. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch hệ tọa độ cảm biến (Sensor Frame Misalignment), cụ thể là sai số ngoại tại (Extrinsic Calibration) giữa LiDAR và camera. Khi đó, vị trí hoặc góc đặt cảm biến trong hệ tọa độ robot chưa được hiệu chuẩn chính xác. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch do sai số hệ tọa độ (Extrinsic Calibration) có thể tăng theo khoảng cách. Đặc biệt, sai số góc tạo ra độ lệch vị trí càng lớn khi vật ở xa. Sai số góc nhỏ có thể gây ra độ lệch ngang lớn ở khoảng cách xa. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do đồng bộ thời gian (Time Offset). Vận tốc càng cao, robot di chuyển càng xa trong cùng một khoảng thời gian trễ, do đó độ lệch giữa điểm LiDAR và vật trong ảnh càng lớn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S1 – chạy 1,5 m/s. Vì vận tốc tịnh tiến lớn nhất nên sai lệch vị trí do độ trễ thời gian thể hiện rõ nhất. Tuy nhiên, S3 cũng rất hữu ích để phát hiện sai lệch thời gian thông qua chuyển động quay. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Kết hợp IMU và Encoder là đáng tin cậy nhất. Encoder cung cấp thông tin về quãng đường và vận tốc di chuyển, IMU cung cấp thông tin về gia tốc và vận tốc góc. Có thể kết hợp hai nguồn bằng bộ lọc Kalman hoặc EKF để ước lượng trạng thái robot. Giữ nguyên mẫu GNSS cuối không phản ánh chuyển động thực tế của robot. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 | 2 khoảng: t = 9,740 s (0,067 s); t = 15,174 s (0,066 s) | — |
| LiDAR | 10,00 | Không có (0) | 88,07 |
| odom | 100,00 | Không có (0) | 9,84 |
| GNSS | 10,00 | 1 khoảng: t = 11,950 s (3,100 s) | 2051,75 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 27,24, encoder 0,62, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế có sai số lệch nền (bias) gần như không đổi $b_a$. Khi tích phân lần 1 để tìm vận tốc, sai số vận tốc tăng tuyến tính theo thời gian $\Delta v(t) = b_a t$. Khi tích phân lần 2 để tìm vị trí, sai số vị trí trở thành $\Delta p(t) = \frac{1}{2} b_a t^2$, nên thời gian tăng gấp đôi thì sai số tăng gấp bốn.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 18,61 px (RMS ở S0) | Sai số lắp đặt (extrinsic) của LiDAR gồm cả lệch xoay $\theta$ và lệch tịnh tiến ngang $d$ | Đo ở đoạn S0 (đứng yên để loại trừ ảnh hưởng độ trễ thời gian) và fit $\Delta u = a + b/Z$ theo khoảng cách tới 6 cọc từ 5,67 m đến 34,70 m (`results/fig_cp4_du_vs_Z.png`): lệch xoay gây hằng số $a = 19{,}84\text{ px}$ không đổi theo $Z$, lệch ngang gây thành phần tỉ lệ $1/Z$ với $b = -17{,}37\text{ px}\cdot\text{m}$ (cọc gần 5,67 m lệch 16,85 px; cọc xa 34,70 m lệch 19,22 px) | θ = 1,423°, d = −3,37 cm; RMS tái chiếu trước/sau khi sửa: 18,61 / 0,12 px | Cập nhật lại ma trận extrinsics ${}^B T_L$ bằng $T_{B\_L,\text{mới}} = \text{make\_T}(\text{rot\_z}(\theta)\,R_{\text{cũ}},\; t_{\text{cũ}} + (0, d, 0))$ | Tệp hiệu chuẩn extrinsics (`calib_corrected.json` / cấu hình URDF/TF của robot), giữ nguyên ${}^B T_C$ theo quy ước |
| Khi chạy: lệch 0,210 m ở S1 (13,59 px) và 0,106 m ở S2 (1,73 px), 232,49 px ở S3 | Độ trễ timestamp $\tau$ giữa thời điểm đo thật của LiDAR và `scan_stamp` do driver gắn lúc nhận dữ liệu | So sánh độ dời vị trí cọc trong $\{W\}$ ở hai tốc độ khác nhau (1,50 m/s ở S1 và 0,75 m/s ở S2): độ dịch tỉ lệ thuận với vận tốc ($\text{ratio} = 1{,}98 \approx 2$); đồng thời quét hàm cost theo $\tau$ (`results/fig_cp5_cost.png`): đường S0 phẳng (~0,9 px), còn S3 (quay 90°/s) tạo đáy cực nhọn tại $\tau = 139{,}75\text{ ms}$ | τ = 139,75 ms; độ dịch ở S1/S2 tại $\tau=0$: 0,210 m / 0,106 m (tỉ số 1,98; ước lượng độc lập $\tau_{S1} = 140{,}03\text{ ms}$, $\tau_{S2} = 141{,}26\text{ ms}$); sau bù $\tau$: độ dịch còn 0,00005 m / 0,0009 m và RMS S1/S2/S3 giảm còn 1,00 / 1,35 / 1,17 px | Bù độ trễ $\tau$ để lấy thời điểm đo thật $t_{\text{point}} = \text{scan\_stamp} - \tau + t_{\text{rel}}$, dùng nội suy pose (odometry) để đồng bộ từ $t_{\text{point}}$ sang $t_{\text{meas}}$ của camera và deskew từng vòng quét | Sửa nguồn gắn timestamp ở driver LiDAR (hoặc dùng PTP/hardware sync để gắn thời điểm đo thật thay vì lúc nhận), và bổ sung bước nội suy pose + deskew trong pipeline ghép cảm biến |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Khi chiếu điểm LiDAR lên ảnh camera ở trạng thái đứng yên, phép biến đổi duy nhất xuất hiện trong phương trình chiếu là ${}^C T_L = ({}^B T_C)^{-1}\,{}^B T_L$. Nếu nhân cả ${}^B T_L$ và ${}^B T_C$ bên trái với cùng một phép biến đổi $E$ bất kỳ thì $({}^B T_C')^{-1}\,{}^B T_L' = ({}^B T_C)^{-1} E^{-1} E\,{}^B T_L = {}^C T_L$ không đổi, nên ảnh chiếu hoàn toàn giống nhau. Do đó dữ liệu camera–LiDAR đứng yên không tách được sai số thuộc ${}^B T_L$ hay ${}^B T_C$; lab phải quy ước giữ cố định ${}^B T_C$ và dồn hiệu chỉnh sang ${}^B T_L$.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Độ lệch do sai số thời gian $\Delta \tau$ tỉ lệ với tốc độ thay đổi vị trí của vật trong hệ camera:
   - Ở **S0** (đứng yên, $v = 0, \omega = 0$): pose không đổi theo thời gian nên `curves.S0` gần như phẳng trong khoảng 0,85–0,97 px trên toàn dải $[-50, 250]\text{ ms}$ (`s0_curve_n_pairs = 816`), không có cực tiểu rõ rệt → không đo được $\tau$.
   - Ở **S2** (chạy thẳng chậm 0,75 m/s): góc nhìn tới các cọc phía trước thay đổi rất chậm theo phương ngang, nên `curves.S2` có đáy rất thoải (chỉ dao động từ 1,99 px ở $-50\text{ ms}$ xuống đáy ~1,26 px rồi lên 1,56 px ở $250\text{ ms}$), dễ bị nhiễu làm lệch ước lượng $\tau$.
   - Ở **S1** (chạy thẳng 1,50 m/s): nhanh gấp đôi S2 nên `curves.S1` có đáy rõ hơn (17,77 px → 0,99 px quanh 138 ms → 13,38 px).
   - Ở **S3** (quay tại chỗ 90°/s): mọi cọc đều quét ngang qua ảnh với tốc độ góc lớn ($\Delta u \approx f\,\omega\,\Delta\tau$), nên `curves.S3` tạo đáy cực nhọn (từ 323,30 px ở $-50\text{ ms}$ tụt xuống 1,30 px tại $140\text{ ms}$ rồi vọt lên 181,72 px ở $250\text{ ms}$), cho phép xác định $\tau$ chính xác nhất (`results/fig_cp5_cost.png`).
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Chỉ với log đứng yên (S0), ta ước lượng được sai số hình học tương đối giữa LiDAR và camera (${}^C T_L$: $\theta, d$) nhờ loại bỏ hoàn toàn sai số thời gian, nhưng **không đo được** độ trễ $\tau$, không kiểm tra được méo quét (deskew), và cũng không tách được sai số tuyệt đối của từng cảm biến so với hệ đế $\{B\}$. Để hiệu chuẩn lại và kiểm tra sau va chạm, log cần gồm: (a) một đoạn **đứng yên** nhìn thấy nhiều vật ở các khoảng cách gần–xa khác nhau để tách $\theta$ và $d$ trong ${}^C T_L$, (b) một đoạn **quay tại chỗ** (như S3) để đo chính xác $\tau$ và kiểm tra deskew, và (c) một đoạn **chạy thẳng** ở ít nhất một tốc độ rõ rệt (như S1/S2) để đối chiếu độc lập độ dịch thế giới $v\tau$ và kiểm chứng lại sai số sau sửa.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 127,00 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −12,75 ms. Giải thích kết quả: Khi dùng calib ban đầu chưa sửa (còn lệch xoay $\theta = 1{,}423^\circ$ và dịch ngang $d = -3{,}37\text{ cm}$), thuật toán tìm $\tau$ đã "kéo" $\tau$ lệch đi $-12{,}75\text{ ms}$ (từ $139{,}75\text{ ms}$ xuống $127{,}00\text{ ms}$) để chuyển động quay ở S3 ($\omega \approx 90^\circ/\text{s} \Rightarrow 90 \times 0{,}01275 \approx 1{,}15^\circ$) bù bớt cho góc lệch hình học $\theta$. Điều này chứng tỏ sai số extrinsics chưa được hiệu chuẩn sẽ làm chệch phép đo độ trễ thời gian $\tau$, nên bắt buộc phải hiệu chuẩn hình học lúc đứng yên (CP4) trước khi ước lượng thời gian (CP5).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Test `test_cp2_camera.py` (kiểm tra `normalize` / `backproject` / `ray` trên ảnh không vuông $c_x \neq c_y$) báo sai lệch toạ độ chuẩn hoá và điểm 3D khôi phục | Trong `normalize`, công thức trừ nhầm $c_y = K[1, 2]$ cho $u$ và $c_x = K[0, 2]$ cho $v$ (bị đảo $c_x, c_y$; ảnh vuông có $c_x = c_y$ không phát hiện được lỗi này) | Sửa thành `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | Test `test_cp3_frames.py` (kiểm tra `chain(A, B)` không giao hoán và ví dụ slide 36) báo sai kết quả ghép ma trận | Vòng lặp nhân ngược thứ tự `out = T @ out`, dẫn tới `chain(A, B, C) = C @ B @ A` thay vì `A @ B @ C` | Sửa thành `out = out @ np.asarray(T, float)` |
| B3 `frames.R_B_from_C` | Test `test_cp3_frames.py` báo `det(R) = -1` (không phải ma trận xoay thuận tay phải) và sai dấu $y_B$ trong phép đổi `{C} → {B}` | Hàng 2 của ma trận là `[1.0, 0.0, 0.0]` cho ra $y_B = +x_C$ thay vì quy ước $y_B = -x_C$ | Sửa hàng 2 thành `[-1.0, 0.0, 0.0]` để có `[[0, 0, 1], [-1, 0, 0], [0, -1, 0]]` |
| B4 `timing.camera_time` | Test `test_cp5_timing.py` báo $\tau$ ước lượng lệch khoảng 30 ms so với đáp án chuẩn | Hàm trả về `cam["t_recv"]` (thời điểm driver nhận ảnh, trễ 30 ms) thay vì `cam["t_meas"]` (thời điểm giữa lúc phơi sáng) | Sửa thành `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo):
1. **Dự đoán 1 — Đúng:** Đứng yên ở S0 vẫn lệch **18,61 px** là do sai số lắp đặt extrinsics ($\theta = 1{,}423^\circ$, $d = -3{,}37\text{ cm}$). Sau khi sửa ${}^B T_L$, RMS giảm xuống **0,12 px**.
2. **Dự đoán 2 — Sai:** Ban đầu dự đoán lệch khi chạy cũng do sai số extrinsics, nhưng thực tế là do **độ trễ đồng bộ thời gian** $\tau = 139{,}75\text{ ms}$. Bằng chứng: dù đã sửa sạch extrinsics ở S0 (còn 0,12 px), tại $\tau = 0$ điểm vẫn dịch **0,210 m** ở S1 (RMS 13,59 px) và lệch **232,49 px** ở S3; sau khi bù $\tau = 139{,}75\text{ ms}$, độ dịch ở S1 giảm còn **0,00005 m** và RMS S1/S2/S3 giảm còn **1,00 / 1,35 / 1,17 px**.
3. **Dự đoán 3 — Đúng một phần (nhầm đơn vị mét và pixel):** Lệch góc làm sai số theo **mét** tăng theo khoảng cách, nhưng chiếu lên **pixel** thì lệch xoay $\Delta u \approx f\tan\theta$ gần như **không đổi** theo $Z$ ($a = 19{,}84\text{ px}$). Ngược lại, **lệch tịnh tiến ngang $d$** mới phụ thuộc khoảng cách theo quy luật $1/Z$ ($b = -17{,}37\text{ px}\cdot\text{m}$), thể hiện qua việc cọc gần 5,67 m lệch 16,85 px còn cọc xa 34,70 m lệch 19,22 px.
4. **Dự đoán 4 — Đúng:** Lệch do đồng bộ thời gian tỉ lệ thuận với vận tốc: tại $\tau = 0$, S1 (1,50 m/s) dịch **0,210 m** còn S2 (0,75 m/s) dịch **0,106 m**, tỉ số **1,98** (gần đúng 2 lần).
5. **Dự đoán 5 — Chưa chính xác (đánh giá S1 cao hơn S3):** Thực tế **S3 (quay 90°/s)** đo $\tau$ rõ hơn S1 rất nhiều vì đáy hàm cost cực nhọn (323,30 px → 1,30 px), trong khi S1 chỉ giảm từ 17,77 px xuống 0,99 px và S2 rất thoải (1,99 → 1,26 px).
6. **Dự đoán 6 — Đúng một phần:** Đúng ở chỗ giữ mẫu GNSS cuối tệ nhất (**45,00 m**) và encoder rất đáng tin (**0,62 m**), nhưng đánh giá quá cao IMU đơn thuần: do tích phân 2 lần bias gia tốc theo $t^2$, IMU trôi tới **27,24 m** sau 30 s (trung bình IMU + encoder cũng sai tới **13,93 m**). Vì vậy trong 3 nguồn đơn lẻ thì **encoder** đáng tin nhất.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140 / 0,017 m (chính xác: 0,1398 / 0,0167 m trên 32 vòng quét đoạn S3, `results/cp5_deskew.json`, hình `results/fig_cp5_deskew.png`).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** biến dạng hình học nội tại trong **một vòng quét LiDAR** (100 ms) do robot di chuyển hoặc quay trong lúc tia laser quét tuần tự từ $t_{\text{rel}} = 0$ đến $0{,}1\text{ s}$ — đưa toàn bộ điểm về cùng một mốc thời gian $t_0$ nên bức tường cong/méo ở S3 thẳng trở lại (RMS giảm từ 14,0 cm xuống 1,67 cm).
- **Không sửa được:** sai số lắp đặt extrinsics (${}^B T_L, {}^B T_C$), độ trễ đồng bộ giữa các cảm biến ($\tau$) nếu dùng sai mốc $t_0$, sai số/nhiễu của chính odometry dùng để nội suy, hay chuyển động của các **vật thể động** (như người đi bộ tự di chuyển trong khi quét).

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Cọc đứng yên thay cho người di chuyển:** Trong thực tế người đi bộ tự di chuyển nên độ lệch còn gồm vận tốc của người, không chỉ vận tốc robot; deskew bằng odometry chỉ bù được chuyển động của robot.
- **Điểm LiDAR đã phân đoạn sẵn và không có nhiễu nền/che khuất:** Thực tế cần detector 2D (Day 18) và phân cụm 3D, dễ bị lệch tâm bounding box hoặc ghép nhầm đối tượng, làm tăng nhiễu ước lượng $\theta, d, \tau$.
- **Camera lý tưởng (`dist = 0`, global shutter, trục quang song song mặt đất):** Camera thật có méo ống kính, rolling shutter (mỗi hàng pixel chụp ở thời điểm khác nhau) và góc nghiêng pitch/roll khi robot rung lắc, khiến phép `depth_from_ground` và phép chiếu đơn giản kém chính xác hơn.
- **Odometry được coi là chuẩn và độ trễ $\tau$ cố định:** Trên robot thật, odometry cũng bị trượt bánh/trôi theo thời gian, còn độ trễ driver có thể biến thiên (jitter, nghẽn CPU/bus) thay vì hằng số cố định 139,75 ms.
- **Không gian phẳng 2D và chỉ 2 bậc tự do $(\theta, d)$:** Robot thật có thể bị lệch cả 6 bậc tự do (roll, pitch, yaw, $t_x, t_y, t_z$) sau va chạm, nên cần quy trình hiệu chuẩn đầy đủ hơn khi triển khai thực tế.
