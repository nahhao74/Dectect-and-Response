# AURA — Nhận biết trạng thái bay và phát hiện gió

AURA là tầng phát hiện của pipeline. Nó trả lời:

1. Drone đang ở chế độ ngang `HOVER` hay `MOVING`?
2. Tín hiệu hiện tại có đủ bằng chứng để kết luận đang có gió hay không?
3. Bằng chứng đó mạnh đến mức nào và dữ liệu có đủ hợp lệ cho tầng sau không?

AURA **không** ước lượng chính xác vector gió và **không** phát lệnh bù. WISE
ước lượng disturbance; AEGIS quyết định và giới hạn gia tốc bù.

ROS 2 package: `aura_data_acquisition`. Runtime hợp nhất hiện dùng entry point
`aura_runtime = aura.combined_runtime_node:main`.

## Trạng thái của các thuật toán

| Thành phần | Có trong source | Đang chạy live | Vai trò hiện tại |
|---|---:|---:|---|
| Mode manager | Có | Có | Chọn HOVER/MOVING từ `TrajectorySetpoint` |
| IMU-change Mahalanobis detector | Có | Có | Fast detector cho HOVER và MOVING |
| Persistent CUSUM-like detector | Có | Có, chỉ HOVER | Giữ bằng chứng gió kéo dài từ roll/pitch effort |
| Xác nhận `2_of_3` | Có | Có, chỉ MOVING | Loại spike một mẫu |
| VAR/VARX | Có | **Không** | Huấn luyện, đánh giá và tạo residual offline |
| VARX residual + CUSUM detector | Có | **Không** | Nhánh tuning/replay offline |

Điểm quan trọng: file `varx.py` và artifacts `varx/*.npz` tồn tại, nhưng node
`aura_runtime` hiện không load các file NPZ này. Runtime load mean, Cholesky,
threshold và dwell từ các detector report đã frozen.

## Luồng runtime hiện tại

```text
PX4 SensorCombined.accelerometer_m_s2
PX4 TrajectorySetpoint
PX4 VehicleAttitudeSetpoint
PX4 VehicleStatus
                 │
                 ▼
     kiểm tra armed, freshness, finite
                 │
                 ▼
     ModeManager chọn HOVER hoặc MOVING
                 │
          ┌──────┴──────┐
          ▼             ▼
  HOVER detector   MOVING detector
  fast + persistent  fast + 2_of_3
          └──────┬──────┘
                 ▼
 wind_active + confidence + valid
                 │
                 ▼
       /<uav>/aura/detection
```

Khi mode đổi, cả detector HOVER và MOVING đều reset. Điều này ngăn history của
mode trước bị dùng cho mode mới.

## 1. Mode manager

Mode được quyết định từ lệnh điều khiển, không từ vận tốc thực. Nếu
`TrajectorySetpoint.position[x,y]` hữu hạn, runtime coi đó là HOVER. Nếu
position không hữu hạn nhưng `velocity[x,y]` hữu hạn, runtime coi đó là
MOVING. Khi không có mode hint trực tiếp, norm velocity reference được dùng:

```text
speed_ref = sqrt(vx_ref² + vy_ref²)
```

Cấu hình hiện tại:

```yaml
hover_max_speed_m_s: 0.2
moving_min_speed_m_s: 0.3
enter_samples: 2
exit_samples: 3
startup_mode: HOVER
```

Hai ngưỡng 0.2 và 0.3 tạo một vùng hysteresis. Drone chỉ vào MOVING sau hai
mẫu liên tiếp vượt 0.3 m/s và chỉ về HOVER sau ba mẫu liên tiếp dưới 0.2 m/s.
Trong lúc mode hint đang chờ đủ số mẫu, output được đánh dấu invalid để tránh
dùng nhầm detector.

## 2. Mahalanobis, whitening và Cholesky là gì?

Đây là ba cách nói về cùng một bước chuẩn hóa thống kê.

Giả sử tín hiệu 2 chiều là:

```text
r = [r_x, r_y]ᵀ
```

Từ dữ liệu nominal không gió, AURA học:

```text
mu    = trung bình của r
Sigma = covariance 2×2 của r
```

Không thể chỉ chia từng trục cho standard deviation vì X và Y có thể tương
quan. Ví dụ rung theo đường chéo làm cả X và Y cùng tăng; covariance phải giữ
được quan hệ đó.

### Cholesky

AURA thêm một epsilon rất nhỏ để covariance luôn khả nghịch rồi phân rã:

```text
Sigma + epsilon I = L Lᵀ
```

`L` là ma trận tam giác dưới gọi là Cholesky factor. Runtime không nghịch đảo
covariance trực tiếp. Nó giải hệ:

```text
L z = r - mu
```

hay:

```text
z = L⁻¹(r - mu)
```

`z` gọi là tín hiệu đã whiten: trong dữ liệu nominal, hai trục có scale gần
nhau và covariance gần ma trận đơn vị.

### Mahalanobis score

Điểm bất thường là:

```text
d² = zᵀz
   = (r-mu)ᵀ Sigma⁻¹ (r-mu)
```

Đây là **bình phương khoảng cách Mahalanobis**, không phải khoảng cách Euclid
thông thường. Nó không có đơn vị. Một thay đổi 0.2 m/s² có thể rất bất thường
trên trục vốn ít nhiễu, nhưng bình thường trên trục có noise lớn; Mahalanobis
xử lý đúng khác biệt đó.

Cholesky không phải detector riêng. Nó chỉ là cách ổn định và rẻ để tính
Mahalanobis score ở runtime.

## 3. Detector HOVER đang chạy

HOVER dùng hai tốc độ bằng chứng.

### 3.1 Fast evidence từ IMU

Với acceleration XY hiện tại `a_k`:

```text
delta_a_k = a_k - a_(k-1)
z_k       = solve(L_imu, delta_a_k - mu_imu)
fast_k    = z_kᵀ z_k
```

Nếu đã qua warmup, không ở command transition và:

```text
fast_k >= fast_threshold
```

thì `wind_active=true` ngay và thời điểm evidence được cập nhật.

Nhánh này nhanh, thích hợp cho onset/gust, nhưng tự nó không giữ được steady
wind vì gia tốc có thể ổn định lại sau khi controller nghiêng drone chống gió.

### 3.2 Persistent evidence từ control effort

HOVER lấy `roll_body` và `pitch_body` trong `VehicleAttitudeSetpoint`. Trong
warmup 1 giây, baseline effort học chậm:

```text
baseline <- baseline + 0.05 × (effort - baseline)
```

Sau warmup:

```text
e_k     = whiten(effort_k - baseline)
level_k = min(norm(e_k), persistent_clip)

C_k = max(0,
          persistent_decay × C_(k-1)
          + level_k
          - persistent_kappa)
```

Đây là accumulator kiểu CUSUM/leaky CUSUM:

- `persistent_decay < 1` làm evidence cũ phai dần.
- `persistent_kappa` là mức phải trả ở mỗi chu kỳ; noise nhỏ không tích mãi.
- `persistent_clip` ngăn một sample cực lớn thống trị accumulator.
- `persistent_threshold` là ngưỡng xác nhận effort kéo dài.

Fast evidence bật alarm. Persistent evidence giúp giữ alarm khi controller
đang liên tục nghiêng để chống steady wind. Runtime còn giới hạn thời gian giữ
HOVER bằng `hover_persistent_hold_max_s=0.75`; không cho persistent state giữ
một alarm cũ vô hạn nếu fast evidence không xuất hiện lại.

### 3.3 Khi nào HOVER clear?

Alarm clear khi đồng thời:

```text
time_since_last_evidence >= clear_dwell_s
persistent_score < persistent_threshold
```

## 4. Detector MOVING đang chạy

MOVING không dùng VARX live. Nó dùng cùng ý tưởng IMU-change nhưng có hai lớp
bảo vệ chống nhầm command transient thành gió.

### 4.1 Reference transition gate

Từ velocity reference:

```text
a_ref_raw = (v_ref,k - v_ref,k-1) / dt
a_ref_f   = alpha × a_ref_f_old + (1-alpha) × a_ref_raw
alpha     = exp(-dt / tau), tau = 0.15 s
```

Gate `reference_transition=true` khi reference acceleration còn lớn, lệnh vừa
đổi đáng kể, command stale, hoặc vẫn nằm trong cửa sổ 0.5 giây sau thay đổi.

### 4.2 Fast score và transition scaling

```text
delta_a_k = a_k - a_(k-1)
z_k       = solve(L_imu, delta_a_k - mu_imu)
raw_k     = z_kᵀ z_k

score_k = raw_k / transition_scale   nếu reference_transition
        = raw_k                      nếu reference ổn định
```

Với `transition_scale=2`, evidence trong lúc đổi lệnh bị giảm một nửa; nó
không bị xóa hoàn toàn nên gió mạnh trong lúc đổi lệnh vẫn có thể được thấy.

### 4.3 Xác nhận 2-of-3

Detector giữ ba score mới nhất rồi lấy score lớn thứ hai:

```text
confirmed_score = second_largest(last_3_scores)
wind_active      = confirmed_score >= fast_threshold
```

Do đó cần ít nhất hai trong ba mẫu vượt ngưỡng. Một spike đơn không đủ bật
alarm. Ở IMU khoảng 250 Hz, ba mẫu chỉ chiếm khoảng 12 ms, nên lớp xác nhận
này rẻ hơn nhiều so với một low-pass dài.

Sau evidence cuối, alarm được giữ `clear_dwell_s=0.6 s` để không nhấp nháy.

## 5. Confidence AURA

MOVING:

```text
confidence = clip(confirmed_score / fast_threshold, 0, 1)
```

HOVER:

```text
evidence_ratio = max(fast_score / fast_threshold,
                     persistent_score / persistent_threshold)
confidence     = clip(evidence_ratio, 0, 1)
```

Confidence chỉ khác 0 khi `wind_active=true`. Nó **không phải xác suất** gió
đúng 80% hay 90%; nó là mức evidence tương đối so với ngưỡng đã tune.

Ví dụ threshold 90:

- score 45: chưa đủ evidence, confidence output 0;
- confirmed score 90: vừa chạm ngưỡng, confidence 1 do ratio bằng 1;
- score 180: vẫn bị cap ở 1.

Điều này cũng giải thích vì sao confidence AURA thường lên 1 rất nhanh sau
khi detector xác nhận. Ramp chậm 0→1 mà ta thấy chủ yếu nằm ở AEGIS.

## 6. VARX trong dự án hoạt động thế nào?

### 6.1 Mô hình

VARX nghĩa là Vector AutoRegressive model with eXogenous input. Với hai trục:

```text
y_k = c
    + A1 y_(k-1) + ... + A_na y_(k-na)
    + B0 u_k     + ... + B_nb u_(k-nb)
    + e_k
```

Trong AURA:

- `y_k = [vx_measured, vy_measured]` trong body FLU;
- MOVING dùng `u_k = [vx_reference, vy_reference]`;
- HOVER đặt `include_inputs=false`, `nb=0`, nên thực chất là VAR;
- `na` là số mẫu vận tốc quá khứ;
- `nb` là số input lag, ngoài input hiện tại `B0 u_k`;
- `e_k` là prediction residual.

Y và U được chuẩn hóa theo mean/std trước khi fit. Feature row gồm bias `1`,
các `y_lag` newest-first và các `u_lag` newest-first.

### 6.2 Huấn luyện ridge

Gọi ma trận feature là `X`, target là `Y`, coefficients là `Theta`:

```text
Theta = solve(XᵀX + lambda I, XᵀY)
```

Bias không bị ridge penalty. Ridge giảm coefficients quá lớn khi các feature
tương quan mạnh.

Các candidate hiện được quét:

```yaml
na: [1, 2, 3, 4, 5, 6, 8, 10, 12]
nb: [0, 1, 2, 3, 4]
ridge: [0, 1e-6, 1e-4, 1e-2, 1e-1]
```

Một candidate bị loại nếu:

- design matrix thiếu rank;
- condition number vượt `1e8`;
- spectral radius vượt `0.999`;
- RMSE không hữu hạn.

Spectral radius kiểm tra phần tự hồi quy có ổn định không. Giá trị ≥1 có thể
làm free-run prediction tự tăng không giới hạn.

Trong các model có one-step RMSE nằm trong 2% model tốt nhất, selector ưu tiên:

1. residual autocorrelation RMS nhỏ;
2. free-run RMSE nhỏ;
3. model ít lag hơn;
4. one-step RMSE nhỏ;
5. spectral radius nhỏ.

Residual ACF nhỏ nghĩa là model đã giải thích được phần động học có cấu trúc;
residual còn lại gần white noise hơn và phù hợp để phát hiện bất thường.

### 6.3 One-step và free-run

- One-step: mỗi dự đoán dùng velocity đo thật trong history. Nó đánh giá sai
  số dự đoán tức thời và không tích lũy lỗi.
- Free-run: dự đoán sau dùng chính các giá trị đã dự đoán trước đó. Nó kiểm tra
  model có ổn định và mô phỏng được chuỗi dài hay không.

### 6.4 VARX từng đi vào detector offline như thế nào?

Trong `tune_detector.py`:

- HOVER dùng one-step prediction;
- MOVING tạo rolling prediction 20 bước;
- residual là `velocity_measured - velocity_predicted`;
- residual nominal được whiten bằng mean/covariance/Cholesky;
- Mahalanobis score và CUSUM được tune trên validation/holdout.

Report đặt tên kiến trúc này là:

```text
HOVER_ONE_STEP_AND_MOVING_20_STEP_VARX_RESIDUAL_CUSUM
```

Đây là đường nghiên cứu/tuning offline. Runtime hợp nhất hiện tại đã chốt
detector IMU-change vì đó là detector được frozen và validation live; không
nên nhìn thấy `varx.py` rồi mặc định rằng prediction VARX đang chạy 250 Hz.

Nếu muốn đưa VARX trở lại runtime, cần thêm một runtime state giữ lag history,
load đúng artifact theo mode, xử lý reset/timestamp/mode transition, sau đó
so paired test với IMU detector hiện tại về latency, false alarm và CPU. Chỉ
viết README không làm VARX trở thành runtime.

## 7. Input và output ROS

PX4 topics dùng QoS best-effort, volatile, depth 20; suffix version được thêm
khi message type yêu cầu.

| Topic | Kiểu | Trường được dùng |
|---|---|---|
| `/<uav>/fmu/out/sensor_combined` | `px4_msgs/SensorCombined` | acceleration X/Y, sample timestamp |
| `/<uav>/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | position/velocity hint, velocity reference |
| `/<uav>/fmu/out/vehicle_attitude_setpoint` | `px4_msgs/VehicleAttitudeSetpoint` | roll/pitch effort cho HOVER persistent branch |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | armed gate |

Output:

| Topic | Kiểu | Nhịp |
|---|---|---:|
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | theo IMU, khoảng 250 Hz |

Các key trong `DiagnosticStatus.values`:

| Key | Ý nghĩa |
|---|---|
| `timestamp_us` | timestamp sensor đã xử lý |
| `mode` | `HOVER` hoặc `MOVING` |
| `wind_active` | detector đã xác nhận gió |
| `persistent_active` | HOVER persistent score đang trên ngưỡng |
| `confidence` | evidence ratio đã cap `[0,1]` |
| `data_quality` | 1 khi runtime valid, ngược lại 0 |
| `fast_score` | Mahalanobis score của IMU change hiện tại |
| `persistent_score` | accumulator HOVER; MOVING xuất 0 |
| `reference_transition` | velocity reference đang chuyển tiếp |
| `mode_age_s` | thời gian ở mode hiện tại |
| `valid` | output đủ điều kiện cho WISE/AEGIS |

Nếu disarmed, command MOVING stale trên 0.10 s, IMU không finite, timestamp
đứt quãng hoặc mode đang chuyển, detector reset/invalid và không cho phép bù.

## 8. Cấu hình và artifacts

Cấu hình vận hành chỉnh tại `../config/pipeline_runtime.yaml`:

- `aura.mode_manager`: mode thresholds và hysteresis;
- `aura.hover_detector`: fast/persistent thresholds và CUSUM parameters;
- `aura.moving_detector`: threshold, dwell, transition scale, confirmation;
- `aura.hover_persistent_hold_max_s`: giới hạn giữ HOVER alarm.

Model search space nằm trong `config/model.yaml`. Mean/Cholesky frozen nằm trong
`artifacts/current/reports`; VARX coefficients nằm trong
`artifacts/current/varx`. Không chỉnh các số model state bằng tay.

## 9. Chất lượng hiện tại

Strong-wind MOVING shadow 5/10/15 N:

| Metric | Kết quả |
|---|---:|
| Event recall | 18/18, 100% |
| Gust recall | 6/6, 100% |
| Strong-event miss | 0/18 |
| Median latency | 5.77 ms |
| Latency p95 | 154.73 ms |
| Gust latency p95 | 28.62 ms |
| Boundary-adjusted false alarms | 0 |
| Boundary-adjusted F1 | 0.940 |

`raw_pass=false` trong report đến từ bảy alarm gần biên nhãn. Với tolerance
30 ms chúng không còn là false alarm. Điều này chứng minh detector runtime
hiện phát hiện đủ strong-wind event; nó không chứng minh VARX runtime.

### 9.1 Strong-wind có turbulence vật lý

Chế độ `--strong-wind-shadow --realistic-wind` giữ lực trung bình của scenario,
đồng thời chồng ba thành phần band-limited deterministic: dao động dọc hướng
gió, dao động crosswind và moment roll/pitch tương đương tâm áp lệch khỏi tâm
khối lượng. Mặc định lần lượt là `12%`, `8%` và lever arm `0.02 m`; tần số
`0.35/0.8/1.4 Hz`. Tất cả phase lấy từ `disturbance_seed`, nên baseline và
pipeline dùng cùng waveform khi chạy từ cùng scenario snapshot.

Đây là nhiễu vật lý tại Gazebo wrench, không phải sửa giả IMU hay velocity đưa
vào PX4. Nhờ vậy bài test vẫn đo khả năng chống gió thay vì khả năng chịu một
tín hiệu FC bị làm sai nhân tạo.

## 10. Cấu trúc source

```text
1_AURA/
├── aura/
│   ├── combined_runtime_node.py # node runtime hợp nhất
│   ├── mode_manager.py          # HOVER/MOVING hysteresis
│   ├── hover_runtime.py         # fast + persistent detector
│   ├── moving_runtime.py        # IMU fast + transition + 2_of_3
│   ├── varx.py                  # model/fit/predict offline
│   ├── train_varx.py            # model selection và publish artifacts
│   ├── evaluate_varx.py         # one-step/free-run/ACF/Ljung-Box
│   └── tune_detector.py         # replay, whitening, threshold/CUSUM tuning
├── aura_data_acquisition/       # collector, scenario, dataset, quality
├── config/                      # model và collection defaults
├── scenarios/                   # scenario YAML nguồn
├── artifacts/current/           # frozen model state và reports
├── data/raw/                    # campaign bất biến, không sửa tay
└── tests/
```

## Build và test

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash
colcon test --packages-select aura_data_acquisition
colcon test-result --verbose
```
