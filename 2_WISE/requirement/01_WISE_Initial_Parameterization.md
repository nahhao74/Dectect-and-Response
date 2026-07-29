# WISE — Giai đoạn 1: Khởi tạo Thông số và Điều kiện Thiết kế

## 1. Mục tiêu

Tài liệu này hướng dẫn khởi tạo toàn bộ thông số cần thiết cho:

> **WISE — Wind Inference via State Estimation**

WISE chạy song song hai bộ quan sát:

1. **HGDO — High-Gain Disturbance Observer**
2. **Lipschitz UIO — Lipschitz Unknown-Input Observer**

Cả hai phải cùng ước lượng một đại lượng vật lý thống nhất:

\[
\hat{\mathbf d}_{xy}
=
\begin{bmatrix}
\hat d_x\\
\hat d_y
\end{bmatrix}
\quad [m/s^2]
\]

Trong tài liệu này, \(\mathbf d_{xy}\) được định nghĩa là **gia tốc nhiễu tổng theo phương ngang** tác động lên động học tịnh tiến của UAV.

Giai đoạn khởi tạo chỉ hoàn tất khi:

- Đơn vị và hệ tọa độ được khóa.
- Tín hiệu đầu vào được xác định.
- Tần số lấy mẫu được khóa.
- Mô hình động học nominal được xác định.
- Thông số vật lý và giới hạn vận hành được xác minh.
- Tham số ban đầu của HGDO được tạo.
- Ma trận và điều kiện thiết kế UIO được xác minh.
- Cấu hình có thể tái tạo bằng một lệnh.
- Không còn giá trị chưa rõ nguồn gốc trong file cấu hình.

---

# 2. Chính sách phiên bản và ghi đè

## 2.1. Không tạo phiên bản nhỏ

Không sử dụng:

```text
wise_config_v1/
wise_config_v1_1/
wise_config_final/
wise_config_final_new/
hgdo_best_2.yaml
uio_latest.yaml
```

Chỉ sử dụng:

```text
config/current/
artifacts/current/
reports/current/
```

## 2.2. Quy tắc ghi đè

Mỗi lần khởi tạo hoặc thiết kế lại:

1. Tạo kết quả trong thư mục tạm.
2. Chạy kiểm tra schema.
3. Chạy kiểm tra dimension và tính hữu hạn.
4. Chạy kiểm tra điều kiện toán học.
5. Chỉ khi tất cả kiểm tra đạt mới thay thế atomic thư mục `current/`.
6. Nếu kiểm tra thất bại, giữ nguyên cấu hình hiện tại.

Lịch sử được quản lý bằng:

- Git commit.
- Hash cấu hình.
- Hash model SAGE đang sử dụng.
- Hash dataset/calibration.
- Checksum artifact.

---

# 3. Cấu trúc thư mục

```text
wise/
├── config/
│   └── current/
│       ├── system.yaml
│       ├── signals.yaml
│       ├── hgdo.yaml
│       ├── uio.yaml
│       ├── limits.yaml
│       └── runtime.yaml
│
├── calibration/
│   ├── raw/
│   └── current/
│       ├── vehicle_parameters.yaml
│       ├── thrust_map.yaml
│       ├── sensor_noise.yaml
│       └── timing_report.md
│
├── artifacts/
│   └── current/
│       ├── hgdo/
│       ├── uio/
│       └── metadata/
│
├── src/
│   └── initialization/
│       ├── parameter_loader.py
│       ├── signal_validator.py
│       ├── model_builder.py
│       ├── hgdo_initializer.py
│       ├── uio_lmi_designer.py
│       └── artifact_writer.py
│
├── tests/
│   └── initialization/
│
└── scripts/
    ├── initialize_wise.py
    ├── calibrate_vehicle.py
    └── verify_initialization.py
```

---

# 4. Ranh giới chức năng của WISE

WISE nhận:

```text
PX4 state snapshot
SAGE mode
SAGE residual context
SAGE data_quality
command/control input
```

WISE xuất:

```text
HGDO disturbance estimate
UIO disturbance estimate
validity
quality
observer disagreement
execution time
```

WISE không:

- Phân loại Hover/Moving độc lập.
- Thay thế detector SAGE.
- Gửi setpoint trực tiếp đến PX4.
- Tự quyết định observer nào được dùng để bù.
- Giải LMI trong runtime.

---

# 5. Step 1 — Khóa định nghĩa disturbance

## 5.1. Mô hình động học ngang

Chọn mô hình:

\[
\dot{\mathbf v}_{xy}
=
\mathbf a_{nom,xy}
+
\mathbf d_{xy}
\]

Trong đó:

- \(\mathbf v_{xy}\): vận tốc UAV theo hệ tọa độ quán tính.
- \(\mathbf a_{nom,xy}\): gia tốc nominal do thrust, attitude và mô hình khí động đã biết.
- \(\mathbf d_{xy}\): gia tốc nhiễu tổng cần ước lượng.

## 5.2. Ý nghĩa disturbance

\(\mathbf d_{xy}\) có thể chứa:

- Lực gió chưa mô hình hóa.
- Sai số khí động còn lại.
- Sai số thrust map nhỏ.
- Model mismatch nhỏ.

Do đó output WISE phải được mô tả là:

> **Estimated horizontal lumped disturbance acceleration**

Không khẳng định output là lực gió thuần túy nếu chưa có thêm cảm biến dòng khí.

## 5.3. Không trộn đơn vị

HGDO và UIO đều phải xuất:

```text
m/s²
```

Nếu một mô hình nội ước lượng lực:

\[
\hat{\mathbf F}_w
\]

phải chuyển đổi trước khi xuất:

\[
\hat{\mathbf d}_{xy}
=
\frac{\hat{\mathbf F}_{w,xy}}{m}
\]

### Phải đạt

- [ ] Đơn vị output được khóa là \(m/s^2\).
- [ ] Frame output được khóa.
- [ ] Sign convention được ghi rõ.
- [ ] Cùng định nghĩa cho HGDO và UIO.
- [ ] AEGIS xác nhận cùng quy ước dấu.

---

# 6. Step 2 — Khóa hệ tọa độ

Chọn một hệ duy nhất cho WISE:

```text
NED
```

hoặc:

```text
ENU
```

Khuyến nghị khi tích hợp sâu PX4:

```text
NED
```

Mọi tín hiệu phải được chuyển về cùng frame trước observer:

```text
vx, vy
ax, ay
disturbance estimate
command
```

## 6.1. Quy tắc

Không được trộn:

- Body \(x-y\) với North-East.
- ENU với NED.
- Acceleration specific-force với inertial acceleration mà không chuyển đổi.
- Quaternion convention khác nhau.

## 6.2. Kiểm tra dấu

Thực hiện test thủ công:

- Nghiêng UAV theo \(+x\), xác minh dấu \(a_x\).
- Lệnh \(v_x>0\), xác minh dấu velocity.
- Gió thổi theo \(+x\), xác minh disturbance estimate theo quy ước.

### Phải đạt

- [ ] Frame được khai báo trong `system.yaml`.
- [ ] Unit test chuyển body-to-inertial đạt.
- [ ] Quaternion normalization đạt.
- [ ] Sign test theo từng trục đạt.
- [ ] Không có phép đổi frame ngầm trong observer.

---

# 7. Step 3 — Xác định dữ liệu đầu vào

## 7.1. Bắt buộc

```text
timestamp
vx
vy
roll
pitch
yaw
thrust_setpoint hoặc normalized thrust
armed
landed
estimator_valid
```

## 7.2. Khuyến nghị mạnh

```text
ax
ay
specific_force_body
angular_rate_x
angular_rate_y
angular_rate_z
mass
battery_voltage
actuator_saturation
tilt_saturation
SAGE mode
SAGE residual
SAGE data_quality
```

## 7.3. Dữ liệu không được dùng nếu không ổn định

Không đưa vào observer nếu:

- Không có trên runtime target.
- Timestamp không đáng tin cậy.
- Tần số thay đổi lớn.
- Đơn vị không xác minh.
- Có delay không được mô hình hóa.

### Phải đạt

- [ ] Signal map hoàn tất.
- [ ] Topic PX4/ROS tương ứng được ghi.
- [ ] Tần số thực tế được đo.
- [ ] Timestamp source được ghi.
- [ ] Unit và frame được ghi.
- [ ] Missing-data behavior được xác định.

---

# 8. Step 4 — Khóa tần số và timing

## 8.1. Tần số mặc định

\[
f_s=100\text{ Hz}
\]

\[
T_s=0.01\text{ s}
\]

Dùng cùng \(T_s\) cho HGDO và UIO trong lần so sánh đầu tiên.

## 8.2. Tần số dữ liệu

| Dữ liệu | Tần số yêu cầu |
|---|---:|
| State snapshot cho observer | 100 Hz |
| Velocity mới | 50–100 Hz |
| Attitude | ≥100 Hz |
| Thrust/control | ≥100 Hz |
| HGDO update | 100 Hz |
| UIO update | 100 Hz |
| Diagnostic | 10–20 Hz |

## 8.3. Quy tắc sample mới

Nếu velocity chỉ có 50 Hz:

- Observer có thể propagation 100 Hz.
- Measurement correction chỉ chạy khi có mẫu velocity mới.
- Không correction hai lần bằng cùng một measurement.
- Timestamp phải được giữ nguyên.

## 8.4. Giới hạn timing

```text
state age < 15 ms
attitude age < 10 ms
control age < 15 ms
observer output age < 20 ms
timestamp skew < 10 ms
```

### Phải đạt

- [ ] Timing report được tạo.
- [ ] Tần số thực được đo tối thiểu 10 phút.
- [ ] Duplicate sample được phát hiện.
- [ ] Stale-data threshold được khóa.
- [ ] \(T_s\) được dùng nhất quán trong rời rạc hóa.

---

# 9. Step 5 — Khởi tạo thông số vật lý UAV

## 9.1. Thông số bắt buộc

```text
mass
gravity
maximum tilt
maximum horizontal acceleration
minimum/maximum thrust
hover thrust
thrust normalization convention
```

## 9.2. Thông số khuyến nghị

```text
drag coefficient x/y
motor/thrust time constant
command-to-thrust delay
payload mass
center-of-mass offset
```

## 9.3. Đo khối lượng

Khối lượng phải được đo, không suy đoán.

Yêu cầu:

```text
measurement resolution <= 1% mass
payload được tính vào tổng mass
battery được tính vào total mass
```

## 9.4. Hover thrust

Thu từ log Hover ổn định:

\[
u_{hover}
=
\operatorname{median}(u_T)
\]

Loại:

- Takeoff.
- Landing.
- Saturation.
- Gió mạnh.
- Battery transient.

## 9.5. Thrust map

Nếu dùng normalized thrust:

\[
T=f_T(u_T,V_{bat})
\]

Tối thiểu phải biết:

- Monotonicity.
- Min/max.
- Hover operating point.
- Delay.

### Phải đạt

- [ ] Mass được đo.
- [ ] Hover thrust được tính.
- [ ] Thrust convention được khóa.
- [ ] Thrust map không NaN/không nghịch dấu.
- [ ] Parameter uncertainty được ghi.

---

# 10. Step 6 — Xây dựng gia tốc nominal

Gia tốc thrust trong hệ quán tính:

\[
\mathbf a_T
=
\frac{T}{m}
R_{I\leftarrow B}
\mathbf e_3
\]

Chiếu phương ngang:

\[
\mathbf a_{nom,xy}
=
\Pi_{xy}
\left(
\frac{T}{m}
R_{I\leftarrow B}
\mathbf e_3
\right)
+
\mathbf a_{drag,model}
\]

Trong NED/ENU, dấu của \(\mathbf e_3\) phải được xác minh theo convention.

## 10.1. Không dùng command thay cho thrust thực nếu không đánh giá delay

Nếu chỉ có thrust setpoint:

- Ghi rõ đây là input command.
- Xác định delay đến thrust thực.
- Có thể dùng first-order actuator model:

\[
\tau_T\dot T+T=K_Tu_T
\]

## 10.2. Kiểm tra nominal acceleration

Trong dữ liệu không gió:

\[
\dot{\mathbf v}_{xy}
-
\mathbf a_{nom,xy}
\]

phải có bias nhỏ và không phân kỳ.

### Phải đạt

- [ ] Hàm `compute_nominal_acceleration()` hoàn tất.
- [ ] Unit test attitude/thrust đạt.
- [ ] Delay model được xác định.
- [ ] Nominal residual không phân kỳ.
- [ ] Saturation được xử lý.

---

# 11. Step 7 — Xác định noise và uncertainty

## 11.1. Noise cần đo

```text
velocity noise
attitude noise
specific-force noise
thrust uncertainty
timestamp jitter
```

## 11.2. Cách đo

Dùng Hover nominal không gió:

- Loại low-frequency drift.
- Tính standard deviation.
- Tính PSD nếu có.
- Tính autocorrelation.
- Tách theo battery/payload nếu cần.

## 11.3. Artifact

```text
calibration/current/sensor_noise.yaml
```

Ví dụ:

```yaml
velocity_std:
  x: ...
  y: ...
attitude_std:
  roll: ...
  pitch: ...
specific_force_std:
  x: ...
  y: ...
timestamp_jitter_ms: ...
```

### Phải đạt

- [ ] Noise statistics được tính.
- [ ] ACF được kiểm tra.
- [ ] Outlier rate được ghi.
- [ ] Noise bounds được dùng khi tuning HGDO.
- [ ] Noise bounds được dùng khi thiết kế UIO.

---

# 12. Step 8 — Khởi tạo HGDO

## 12.1. Mô hình cơ sở theo từng trục

\[
\dot v
=
a_{nom}+d
\]

\[
\dot d=w_d
\]

với \(w_d\) bị chặn.

Dạng observer bậc hai:

\[
\dot{\hat v}
=
a_{nom}
+
\hat d
+
\frac{\alpha_1}{\epsilon}
(v-\hat v)
\]

\[
\dot{\hat d}
=
\frac{\alpha_2}{\epsilon^2}
(v-\hat v)
\]

Dùng độc lập hoặc dạng vector cho \(x,y\).

## 12.2. Tham số ban đầu

```text
epsilon
alpha_1
alpha_2
correction_limit
disturbance_limit
disturbance_rate_limit
startup_ramp_time
measurement_deadband
```

## 12.3. Chọn polynomial observer

Chọn:

\[
s^2+\alpha_1s+\alpha_2
\]

Hurwitz.

Ví dụ thiết kế từ hai cực chuẩn hóa:

\[
(s+\omega_o)^2
=
s^2+2\omega_os+\omega_o^2
\]

Sau đó ánh xạ về cấu trúc \(\epsilon\).

Không sao chép gain từ UAV khác.

## 12.4. Quy trình tuning ban đầu

1. Chọn bandwidth observer thấp vừa phải.
2. Chạy nominal log.
3. Đo noise amplification.
4. Tăng bandwidth từng bước.
5. Dừng khi latency cải thiện không đáng kể hoặc noise tăng mạnh.
6. Khóa gain trước flight test.

## 12.5. Chống peaking

Bắt buộc:

- Khởi tạo \(\hat v_0=v_0\).
- Khởi tạo \(\hat d_0=0\) hoặc estimate hợp lý.
- Saturate correction term.
- Saturate disturbance output.
- Rate limit.
- Startup ramp.
- Ignore invalid measurements.

### Phải đạt

- [ ] Polynomial Hurwitz.
- [ ] Gain được sinh từ config, không hard-code.
- [ ] Peaking protection hoàn tất.
- [ ] Output unit \(m/s^2\).
- [ ] 100 Hz discrete implementation được xác định.
- [ ] Nominal noise test đạt trước khi sang xây dựng.

---

# 13. Step 9 — Khởi tạo Lipschitz UIO

## 13.1. Chọn augmented state

Một cấu trúc phù hợp:

\[
\mathbf z
=
\begin{bmatrix}
\mathbf v_{xy}\\
\mathbf d_{xy}
\end{bmatrix}
\]

Giả định disturbance thay đổi bị chặn:

\[
\dot{\mathbf d}_{xy}
=
\mathbf w_d
\]

Mô hình:

\[
\dot{\mathbf z}
=
A_a\mathbf z
+
B_a\mathbf u
+
\Phi_a(\mathbf z,\mathbf u)
+
G_aw_d
\]

\[
\mathbf y=C_a\mathbf z
\]

Observer:

\[
\dot{\hat{\mathbf z}}
=
A_a\hat{\mathbf z}
+
B_a\mathbf u
+
\Phi_a(\hat{\mathbf z},\mathbf u)
+
L
(\mathbf y-C_a\hat{\mathbf z})
\]

Output:

\[
\hat{\mathbf d}_{UIO}
=
\begin{bmatrix}
\hat z_3\\
\hat z_4
\end{bmatrix}
\]

## 13.2. Điều kiện cần kiểm tra

- Observability hoặc detectability của augmented pair.
- Rank condition theo cấu trúc UIO đã chọn.
- Lipschitz continuity trong miền vận hành.
- LMI feasibility.
- Matrix condition number.
- Output reconstruction consistency.

## 13.3. Xác định Lipschitz bound

Phải giới hạn miền:

```text
velocity range
roll/pitch range
thrust range
payload range
```

Ước lượng:

\[
\|\Phi(z_1,u)-\Phi(z_2,u)\|
\le
\gamma
\|z_1-z_2\|
\]

Cách xác định:

1. Analytical Jacobian bound nếu có.
2. Grid search trên miền vận hành.
3. Automatic differentiation và lấy upper bound.
4. Thêm safety margin hợp lý.

Không chọn \(\gamma\) tùy ý.

## 13.4. LMI offline

Một sufficient-condition template có thể được xây dựng dưới dạng:

\[
\begin{bmatrix}
\operatorname{He}(PA_a-YC_a)
+
\frac{\gamma^2}{\eta}I
&
P
\\
P
&
-\frac{1}{\eta}I
\end{bmatrix}
\prec0
\]

với:

\[
P\succ0,\quad \eta>0
\]

Sau khi giải:

\[
L=P^{-1}Y
\]

LMI cụ thể phải khớp với theorem và cấu trúc UIO được chọn; không dùng template này mà không kiểm tra derivation.

## 13.5. LMI không chạy online

Runtime chỉ tải:

```text
A_a
B_a
C_a
L
normalization
domain limits
```

### Phải đạt

- [ ] Augmented state được khóa.
- [ ] Dimension matrices đúng.
- [ ] Observability/detectability đạt.
- [ ] Rank condition đạt.
- [ ] Lipschitz bound có nguồn.
- [ ] LMI feasible.
- [ ] Gain \(L\) hữu hạn.
- [ ] Closed-loop error matrix ổn định theo điều kiện thiết kế.
- [ ] Artifact UIO được export.

---

# 14. Step 10 — Khởi tạo giới hạn vật lý

Bắt buộc khai báo:

```text
disturbance_accel_max
disturbance_rate_max
observer_state_max
innovation_max
startup_ramp_time
stale_timeout
quality_threshold
disagreement_threshold
```

## 14.1. Cách chọn

Không chọn từ cảm tính.

Dựa trên:

- Khả năng tilt/thrust UAV.
- Wind test dự kiến.
- Giới hạn an toàn AEGIS.
- Sensor noise.
- Maximum expected gust.
- Simulation sweep.

### Phải đạt

- [ ] Tất cả limit có đơn vị.
- [ ] Limit lớn hơn disturbance dự kiến.
- [ ] Limit nhỏ hơn mức có thể gây lệnh nguy hiểm.
- [ ] HGDO/UIO dùng cùng output limit.
- [ ] AEGIS xác nhận tương thích.

---

# 15. Step 11 — Tạo cấu hình chuẩn

Ví dụ `config/current/system.yaml`:

```yaml
sampling:
  observer_hz: 100
  dt_s: 0.01

frame:
  name: NED
  disturbance_unit: m_s2

vehicle:
  mass_kg: ...
  gravity_m_s2: 9.80665
  hover_thrust: ...

input_limits:
  velocity_m_s: ...
  tilt_rad: ...
  thrust_normalized: ...

timing:
  state_age_max_ms: 15
  observer_stale_ms: 20
```

Ví dụ `hgdo.yaml`:

```yaml
order: 2
epsilon: ...
alpha_1: ...
alpha_2: ...
correction_limit: ...
disturbance_limit_m_s2: ...
disturbance_rate_limit_m_s3: ...
startup_ramp_s: ...
```

Ví dụ `uio.yaml`:

```yaml
augmented_state:
  size: 4
lipschitz_gamma: ...
domain:
  velocity_m_s: [...]
  tilt_rad: [...]
gain_matrix_file: artifacts/current/uio/L.bin
disturbance_limit_m_s2: ...
```

### Phải đạt

- [ ] Schema validation đạt.
- [ ] Không thiếu giá trị.
- [ ] Không có placeholder trong production.
- [ ] Hash được sinh.
- [ ] Config có thể load trên Python và C++.

---

# 16. Step 12 — Kiểm tra khởi tạo bằng log replay

Trước khi xây dựng đầy đủ:

1. Load một log nominal.
2. Tạo state snapshot.
3. Tính \(\mathbf a_{nom}\).
4. Khởi tạo HGDO.
5. Load UIO matrices.
6. Chạy 60 giây.
7. Kiểm tra NaN/Inf, peaking và output bounds.

### Phải đạt

```text
no NaN/Inf
no dimension error
no timestamp inversion
HGDO không peaking vượt giới hạn
UIO không divergence
output age hợp lệ
```

### Trạng thái tiến độ

- [ ] Replay Hover nominal đạt.
- [ ] Replay Moving nominal đạt.
- [ ] Startup test đạt.
- [ ] Missing-sample test đạt.
- [ ] Stale-data test đạt.

---

# 17. Ngân sách tính toán giai đoạn khởi tạo

Thiết kế phải hướng đến:

| Thành phần | Average mục tiêu |
|---|---:|
| Nominal acceleration | < 0.2 ms |
| HGDO | < 0.5 ms |
| UIO | < 1.0 ms |
| Health checks | < 0.2 ms |
| Toàn WISE tuần tự | < 2.0 ms |

Tại:

\[
T_s=10\text{ ms}
\]

Worst-case toàn WISE:

\[
<4\text{ ms}
\]

---

# 18. Checklist hoàn tất giai đoạn

- [ ] Disturbance definition khóa.
- [ ] Frame khóa.
- [ ] Signal map khóa.
- [ ] Timing khóa.
- [ ] Vehicle parameters xác minh.
- [ ] Thrust map xác minh.
- [ ] Nominal acceleration hoàn tất.
- [ ] Sensor noise report hoàn tất.
- [ ] HGDO initial parameters hoàn tất.
- [ ] HGDO peaking protection hoàn tất.
- [ ] UIO augmented model hoàn tất.
- [ ] Lipschitz bound hoàn tất.
- [ ] UIO rank/observability checks đạt.
- [ ] LMI feasible.
- [ ] Limits khóa.
- [ ] Config schema đạt.
- [ ] Replay initialization đạt.
- [ ] `config/current/` được ghi đè atomic.
- [ ] Không tạo phiên bản nhỏ.

---

# 19. Lệnh triển khai chuẩn

```bash
python scripts/initialize_wise.py \
    --calibration calibration/raw \
    --sage-artifacts ../sage/artifacts/current \
    --output-temp artifacts/current.tmp \
    --overwrite-current-on-pass
```

---

# 20. Definition of Done

> Giai đoạn khởi tạo WISE hoàn tất khi HGDO và Lipschitz UIO sử dụng cùng định nghĩa disturbance, cùng frame, cùng tần số 100 Hz; tất cả thông số vật lý có nguồn; UIO vượt qua điều kiện rank, observability và LMI; HGDO có bảo vệ peaking; và cấu hình `current/` chỉ được ghi đè sau khi toàn bộ kiểm tra khởi tạo PASS.
