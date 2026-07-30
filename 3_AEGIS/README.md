# AEGIS — Quyết định và tạo lệnh bù an toàn

AEGIS là tầng cuối của pipeline. Nó kết hợp:

- AURA: có gió hay không, mode và evidence quality;
- WISE: vector disturbance estimate và observer quality;
- PX4: velocity, reference, armed/offboard/landed và allocator state.

Sau đó AEGIS tạo horizontal acceleration bù theo NED. Node AEGIS luôn publish
shadow output. Trong campaign, collector chỉ chèn output này vào
`TrajectorySetpoint.acceleration` khi `AEGIS_ACTIVE=1`.

ROS 2 package: `aegis_control`. Runtime: `aegis_shadow`.

## Trạng thái thuật toán

| Thành phần | Đang chạy live | Trạng thái |
|---|---:|---|
| Wind feedforward từ HGDO | Có | Đã kiểm chứng 5/10/15 N |
| Confidence/health gate | Có | Safety contract hiện tại |
| Velocity P feedback | Có | Đã nằm trong strong-wind contract |
| Velocity I feedback | Có | PI04 đã kiểm chứng 18/18 |
| Filtered velocity D | Có trong source/config | Paired performance chưa có |
| VARX controller | Không | Không tồn tại trong AEGIS runtime hiện tại |

PI04 giảm active RMS từ `0.7793` xuống `0.7702 m/s`, nhưng chủ yếu giảm biên
độ và chưa thay đổi đủ transient. Cấu hình PID mới là candidate kế tiếp, chưa
được tuyên bố tốt hơn trước paired campaign.

## Luồng end-to-end

```text
AURA diagnostics ───────► wind/mode/data-quality gate ─────┐
WISE HGDO/UIO ──────────► observer validity/quality ───────┤
PX4 status/allocator ───► flight safety gate ──────────────┤
PX4 v_ref - v_measured ─► PID velocity feedback ───────────┤
                                                           ▼
                                        raw compensation acceleration
                                                           │
                                        axis → norm → rate → filter
                                                           │
                                                           ▼
                              /<uav>/aegis/compensation_shadow_ned
                                                           │
                       collector: enabled + age + finite + norm validation
                                                           │
                                                           ▼
                                  TrajectorySetpoint.acceleration[x,y]
```

AEGIS chạy 100 Hz (`dt=0.01 s`). Nó không điều khiển motor trực tiếp; PX4 vẫn
đóng vòng velocity/position/attitude/rate và phân bổ motor.

## 1. Frame và dấu của các vector

WISE publish disturbance theo NED:

```text
d_hat = [d_N, d_E] [m/s²]
```

Positive `d_N` nghĩa là disturbance làm tăng acceleration North. Feedforward
phải ngược dấu:

```text
a_ff = -confidence × gain × d_hat
```

Velocity error:

```text
e_v = v_reference_NED - v_measured_NED
```

Nếu drone chậm hơn reference theo North, `e_v,N > 0`; feedback tạo acceleration
North dương để kéo velocity lên. Vì thế feedback dùng dấu dương:

```text
a_fb = Kp e_v + Ki integral(e_v dt) + Kd filtered_derivative(e_v)
```

## 2. Chọn observer

Mỗi observer sample chỉ hợp lệ khi:

```text
sample.valid = true
0 <= age <= stale_limit_s
quality >= observer_quality_min
vector finite
norm(vector) <= observer_norm_limit_m_s2
```

Cấu hình hiện tại:

```yaml
preferred_observer: HGDO       # lấy từ wise.moving.observer
allow_backup: false
observer_quality_min: 0.5
observer_norm_limit_m_s2: 8.0
stale_limit_s: 0.03
```

Với `allow_backup=false`, HGDO không hợp lệ thì AEGIS không chuyển sang UIO;
nó đi về fallback. Quyết định này xuất phát từ strong-wind replay: UIO từng
overestimate biên độ mạnh.

Nếu bật backup, logic cũ hoạt động như sau:

- preferred invalid nhưng observer kia valid: dùng observer kia;
- cả hai valid: tính norm chênh lệch vector;
- agreement giảm tuyến tính khi disagreement tiến tới threshold;
- chỉ một observer valid: dùng `single_observer_agreement`.

Hiện tại `allow_backup=false` nên agreement của HGDO được đặt 1.0. AEGIS không
còn bị UIO kéo confidence xuống.

## 3. Confidence và health gate

### 3.1 Target confidence

AEGIS trước tiên kiểm tra điều kiện nhị phân:

```text
mode từ AURA == mode AEGIS
wind_active
AURA valid
PX4 estimator XY valid
offboard
armed
not landed
not actuator/tilt/thrust saturated
observer hợp lệ
```

Ở HOVER, runtime còn yêu cầu AURA `persistent_active=true`; fast alarm đơn lẻ
không đủ mở bù HOVER. Ở MOVING, `wind_active=true` là đủ vì detector đã có
xác nhận `2_of_3`.

Chỉ cần một điều kiện sai, target confidence bằng 0.

Nếu tất cả đúng, MOVING target là:

```text
C_target = clip(
    aura_confidence^moving_confidence_exponent
    × aura_data_quality
    × observer_quality
    × observer_agreement,
    0, 1)
```

Cấu hình exponent hiện là 0.25. Lũy thừa nhỏ hơn 1 làm confidence thấp được
nâng mềm lên, ví dụ:

```text
0.1^0.25 ≈ 0.562
0.5^0.25 ≈ 0.841
1.0^0.25 = 1
```

Điều này giúp MOVING phản ứng sớm hơn nhưng vẫn giữ được quality/health gate.

### 3.2 Effective confidence ramp

AEGIS không gán thẳng `C=C_target`. Nó move-towards với hai tốc độ:

```text
rise = 2.0 /s
fall = 10.0 /s
dt   = 0.01 s

max increase/cycle = 0.02
max decrease/cycle = 0.10
```

Nếu target bằng 1:

- 0→0.5 mất khoảng 0.25 s;
- 0→1 mất khoảng 0.5 s;
- 1→0 mất khoảng 0.1 s.

Ramp này không phải detector và không phải low-pass sensor chính. Nó là **van
trust** để một sample mới không bật toàn bộ feedforward tức thời, đồng thời
đóng nhanh khi mất an toàn.

### 3.3 Có bộ lọc nhiễu thì bỏ confidence được không?

Không nên bỏ toàn bộ. Bộ lọc chỉ xử lý noise của một tín hiệu. Confidence còn
mang các thông tin mà filter không biết:

- AURA có thật sự xác nhận gió;
- observer còn fresh và valid;
- observer có đang chạm limiter;
- drone còn armed/offboard/airborne;
- allocator còn headroom;
- mode có đúng không.

Nếu một filter mới chứng minh được onset không giật và false alarm thấp, có thể
tăng `confidence_rise_per_s`, giảm exponent dependence hoặc dùng confidence
nhị phân trong MOVING. Nhưng health gate về validity/freshness/saturation vẫn
phải tồn tại.

`AegisInput` và core có ba cờ `actuator_saturated`, `tilt_saturated` và
`thrust_saturated`. Runtime node hiện chỉ nối `ControlAllocatorStatus` thành
`actuator_saturated`; hai cờ tilt/thrust riêng vẫn dùng giá trị mặc định false.
Vì vậy tài liệu không coi chúng là telemetry đang được nối đầy đủ.

## 4. Gain schedule của feedforward

MOVING có hai gain:

```yaml
moving_fast_gain: 0.4
moving_fast_duration_s: 0.8
moving_gain: 1.2
moving_rearm_clear_s: 1.0
```

Khi wind event mới bắt đầu sau ít nhất 1 s clear:

```text
0 đến 0.8 s: gain nội suy smoothstep từ 0.4 đến 1.2
sau 0.8 s:   gain = 1.2
```

Tên `fast_gain` là gain đầu pha. Runtime không còn nhảy bậc từ 0.4 lên
1.2: nó dùng `p²(3-2p)` để blend liên tục, có slope bằng 0 tại hai
đầu. Việc này giữ onset sớm nhưng giảm jerk do gain switch.

Feedforward:

```text
a_ff,k = -C_k × K_wind,k × d_hat_k
```

Ví dụ `d_hat=[2,0]`, confidence 1:

- fast phase: `a_ff=[-0.8,0] m/s²`;
- steady phase raw: `[-2.4,0] m/s²`, sau đó limiter cap.

Thử `moving_fast_gain=1.0` trước đây tăng kết quả 5/10 N và gust nhưng làm 15 N,
ramp và consistency xấu hơn; cấu hình được trả về 0.4.

## 5. Velocity PID feedback

### 5.1 Nhánh P

```text
e_v,k = v_ref,k - v_meas,k
a_P,k = Kp e_v,k
Kp = 0.8 s^-1
```

P sửa sai ngay sau khi velocity đã lệch. Nếu error 0.4 m/s thì P tạo
0.32 m/s² trước limiter.

### 5.2 Nhánh I thử nghiệm

```text
I_k = I_(k-1) + dt e_v,k
I_k = norm_clip(I_k, I_limit)
a_I,k = Ki I_k
```

Cấu hình:

```yaml
moving_velocity_integral_gain_s2_inv: 0.2
moving_velocity_integral_limit_m: 0.6
```

Đơn vị integral là mét vì `(m/s)×s=m`. Khi velocity reference không đổi, tích
phân velocity error gần bằng position drift tích lũy. Nó không hoàn toàn giống
position error PX4 vì integral reset theo wind/health gate và reference có thể
thay đổi.

Max norm contribution của I trong candidate PID trước limiter:

```text
Ki × I_limit = 0.2 × 0.6 = 0.12 m/s²
```

Integral chỉ chạy khi:

- mode là MOVING;
- `C_target > 0`, tức health gate đang hợp lệ;
- velocity error finite.

Hết gió, velocity reference stale hoặc mất health gate làm integral reset về
`[0,0]`. Khi hard axis/norm limit đang bị đẩy thêm cùng hướng error, integral
đóng băng; nếu error giúp kéo output khỏi saturation thì integral được phép
unwind. Rate limiting đơn thuần không đóng băng I.

### 5.3 Nhánh D đã lọc

```text
raw_error_rate = (e_v,k - e_v,k-1) / dt
filtered_rate  = low_pass(raw_error_rate, tau=0.15 s)
a_D            = Kd × filtered_rate
```

Candidate hiện dùng `Kd=0.05`. D phản ứng khi error đang tăng và giảm lực khi
error quay đầu, nhằm giảm peak/overshoot. Trong `reference_transition`, D reset
về 0 để tránh derivative kick do reference đổi đột ngột.

### 5.4 Công thức đầy đủ hiện tại

```text
a_raw = -C × K_wind × d_hat
        + Kp × e_v
        + Ki × I
        + Kd × filtered_derivative(e_v)
```

Confidence chỉ nhân feedforward. PID không phải chờ effective confidence lên 1,
nhưng chỉ được mở khi target health/confidence khác 0. Đây là cách PID sửa sai
velocity sớm mà không bỏ safety gate.

## 6. Chuỗi limiter

Raw compensation đi qua đúng thứ tự:

### 6.1 Axis clamp

```text
a_axis,x = clip(a_raw,x, -2.0, 2.0)
a_axis,y = clip(a_raw,y, -2.0, 2.0)
```

### 6.2 Vector norm clamp

```text
if norm(a_axis) > 2.5:
    a_norm = 2.5 × a_axis / norm(a_axis)
```

### 6.3 Rate limit

```text
delta = a_norm - a_previous
norm(delta) <= acceleration_rate_limit × dt
```

Với 5 m/s³ và dt 0.01, vector chỉ đổi tối đa 0.05 m/s² mỗi chu kỳ. Từ 0 lên
2.5 m/s² cần tối thiểu khoảng 0.5 s nếu target không đổi.
Chỉ sau khi `wind_active=false`, nếu norm target nhỏ hơn norm output hiện
tại, fall rate 10 m/s³ đưa 2.5 m/s² về 0 trong khoảng 0.25 s. Khi
wind còn active, mọi thay đổi target vẫn dùng 5 m/s³ để không tăng jitter.

### 6.4 Optional exponential filter

```text
a_out = alpha × a_rate_limited + (1-alpha) × a_previous
```

Candidate smoothing dùng `filter_alpha=0.6` để giảm bước nhảy acceleration
setpoint sau rate trong cả pha active và clear. Fall-rate vẫn cao hơn rise-rate,
nhưng không được bypass low-pass để tránh giật lệnh.
limiter. Ở 100 Hz, filter này chỉ thêm độ trễ cỡ vài mili-giây.

Diagnostic `saturated=true` khi raw khác output sau bất kỳ limiter/filter nào,
kể cả rate limiting. Nó không nhất thiết nghĩa motor đã saturation.

## 7. Collector áp lệnh vào PX4

Node AEGIS publish:

```text
/<uav>/aegis/compensation_shadow_ned
geometry_msgs/Vector3Stamped
frame_id = "ned"
```

Collector chỉ dùng vector khi:

```text
AEGIS_ACTIVE=1
message tồn tại
0 <= age <= 0.03 s
x,y finite
norm(x,y) <= AEGIS_MAX_COMPENSATION_M_S2
```

Nếu bất kỳ điều kiện nào sai, collector ghi:

```text
TrajectorySetpoint.acceleration = [NaN, NaN, NaN]
```

PX4 khi đó dùng nominal velocity/position controller, không giữ lệnh bù cũ.
Khi hợp lệ:

```text
TrajectorySetpoint.acceleration = [a_N, a_E, NaN]
```

Chỉ X/Y được feedforward; Z vẫn do PX4 position hold điều khiển.

## 8. Fallback state

| State | Ý nghĩa |
|---|---|
| `NORMAL` | preferred observer hợp lệ và health gate mở |
| `DEGRADED` | đang dùng backup observer; hiện không xảy ra khi backup=false |
| `RAMP_TO_ZERO` | input vừa invalid nhưng rate limiter chưa đưa output về 0 |
| `PX4_NOMINAL_ONLY` | output đã về 0; PX4 chạy nominal |

Khi target confidence về 0, effective confidence giảm theo fall rate. Tuy
nhiên collector freshness/norm gate và AEGIS output ramp vẫn ngăn giữ lệnh vô
hạn.

## 9. Nguồn của độ trễ

Các thành phần xảy ra chồng lấn, không cộng số học đơn giản:

```text
gió tác động
  │
  ├─ AURA xác nhận: median ~5.8 ms, p95 cao hơn với ramp
  ├─ WISE thấy velocity innovation và hội tụ: median ~185 ms
  ├─ AEGIS confidence ramp: tối đa ~0.5 s đến 1
  ├─ AEGIS fast gain 0.4: kéo dài 0.8 s
  ├─ output rate limit: tối thiểu ~0.4 s để 0→2 m/s²
  └─ PX4 + thân drone: plant response
```

Vì vậy không đúng nếu nói toàn bộ độ trễ là do “confidence chống giật cảm
biến”. Confidence chỉ là một phần. WISE observer latency, gain schedule, rate
limit và plant đều đóng góp.

Nhánh PID không xóa các delay trên. Nó dùng velocity error thực để thêm lực
sửa sai trong khi feedforward còn thiếu biên độ.

## 10. VARX có ở đâu và tại sao không thấy trong AEGIS?

VARX hiện nằm trong AURA offline:

```text
y_k = c + sum(A_i y_k-i) + sum(B_j u_k-j) + residual
```

Nó được dùng để model nominal velocity và tạo residual cho detector tuning.
AEGIS hiện không import `aura.varx`, không load `varx/*.npz`, và không có VARX
coefficients trong `AegisConfig`. Do đó nói “AEGIS đang dùng VARX để dự đoán
lệnh bù” là sai với source hiện tại.

Có ba hướng có thể phát triển:

### Hướng A — PI hiện tại

Dùng error đo thật. Dữ liệu ít, dễ quan sát, runtime rẻ. Nhược điểm: chỉ phản
ứng sau khi velocity đã lệch. Đây là hướng nhỏ nhất đang được thử.

### Hướng B — derivative/predictor ngắn

```text
e_pred = e_v + horizon × filtered_derivative(e_v)
a_fb   = Kp e_pred + Ki I
```

Phản ứng nhanh hơn nhưng derivative nhạy noise. Chỉ nên thêm khi PI chứng minh
thiếu onset response.

### Hướng C — VARX response predictor

Cần huấn luyện model khác VARX detector của AURA. Input/target phù hợp hơn là:

```text
inputs  = [v_ref, v_meas, d_hat, a_comp_limited,
           confidence, saturation flags]
target  = velocity error ở horizon kế tiếp
```

AEGIS có thể đánh giá một tập nhỏ candidate compensation đã qua limiter, dùng
VARX dự đoán error tương lai, rồi chọn candidate giảm error nhưng vẫn trong
safety envelope. Không nên để VARX phát acceleration không giới hạn trực tiếp.

Để đưa hướng C vào runtime phải có:

- dataset paired có cả lệnh bù và response, không chỉ nominal AURA dataset;
- train/validation/holdout tách theo scenario/seed;
- kiểm tra free-run stability và out-of-distribution behavior;
- prediction freshness và fallback khi history thiếu;
- acceptance về onset latency, RMS, overshoot, settling, saturation và CPU;
- so với PI trên cùng scenario SHA256.

Hiện chưa có bằng chứng PI thất bại đủ để trả chi phí phức tạp này. Vì thế
VARX controller được ghi rõ là hướng phát triển, không giả vờ là runtime.

## 11. Mahalanobis và Cholesky có nằm trong AEGIS không?

Không. Chúng nằm trong AURA để chuẩn hóa residual/IMU evidence. AEGIS hiện dùng:

- norm Euclid cho observer disagreement;
- scalar confidence product;
- axis/norm/rate limiter.

Nếu sau này học covariance của prediction error trong VARX controller, AEGIS
có thể dùng Mahalanobis distance như uncertainty/OOD gate. Nhưng source hiện
tại chưa làm việc này.

## 12. ROS input/output

Input:

| Topic | Kiểu | Trường dùng |
|---|---|---|
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | mode, wind, confidence, quality, valid |
| `/<uav>/wise/diagnostics` | `diagnostic_msgs/DiagnosticArray` | HGDO/UIO valid, quality |
| `/<uav>/wise/hgdo/disturbance_ned` | `geometry_msgs/Vector3Stamped` | preferred disturbance estimate |
| `/<uav>/wise/uio/disturbance_ned` | `geometry_msgs/Vector3Stamped` | backup/diagnostic estimate |
| `/<uav>/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | velocity, XY validity |
| `/<uav>/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | velocity reference |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | armed/offboard |
| `/<uav>/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | landed |
| `/<uav>/fmu/out/control_allocator_status` | `px4_msgs/ControlAllocatorStatus` | thrust/torque achieved |

Output:

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/<uav>/aegis/compensation_shadow_ned` | `geometry_msgs/Vector3Stamped` | limited acceleration NED, 100 Hz |
| `/<uav>/aegis/diagnostics` | `diagnostic_msgs/DiagnosticArray` | quyết định và runtime state |

Diagnostic keys chính:

| Key | Ý nghĩa |
|---|---|
| `selected_observer` | HGDO/UIO/NONE |
| `selected_disturbance_*` | estimate được chọn |
| `effective_confidence` | confidence sau ramp |
| `raw_compensation_*` | trước limiter |
| `compensation_*` | sau limiter |
| `velocity_feedback_*` | tổng P+I+D feedback |
| `velocity_proportional_*` | riêng thành phần P, m/s² |
| `velocity_integral_*` | riêng thành phần I, m/s² |
| `velocity_derivative_*` | riêng thành phần D đã lọc, m/s² |
| `velocity_error_rate_*` | đạo hàm error đã lọc, m/s² |
| `velocity_error_integral_*` | state I, đơn vị m |
| `saturated` | một limiter/filter đã thay đổi raw output |
| `fallback_state` | NORMAL/DEGRADED/RAMP_TO_ZERO/PX4_NOMINAL_ONLY |
| `execution_ms` | thời gian xử lý một update |

`shadow_mode=true` và `px4_setpoint_published=false` mô tả node AEGIS: chính
collector là node publish TrajectorySetpoint có acceleration đã kiểm tra.

## 13. Cấu hình hiện tại

Chỉnh tại `../config/pipeline_runtime.yaml`, phần `aegis`:

```yaml
aegis:
  maximum_compensation_m_s2: 2.5
  allow_backup: false
  hover_gain: 0.3
  moving_gain: 1.2
  moving_fast_gain: 0.4
  moving_fast_duration_s: 0.8
  moving_rearm_clear_s: 1.0
  moving_binary_confidence: false
  moving_confidence_exponent: 0.25
  moving_velocity_feedback_gain_s_inv: 0.8
  moving_velocity_integral_gain_s2_inv: 0.2
  moving_velocity_integral_limit_m: 0.6
  moving_velocity_derivative_gain: 0.05
  moving_velocity_derivative_filter_tau_s: 0.15
  observer_quality_min: 0.5
  single_observer_agreement: 0.7
  disagreement_limit_m_s2: 0.5
  observer_norm_limit_m_s2: 8.0
  stale_limit_s: 0.03
  confidence_rise_per_s: 2.0
  confidence_fall_per_s: 10.0
  acceleration_axis_limit_m_s2: 2.0
  acceleration_norm_limit_m_s2: 2.5
  acceleration_rate_limit_m_s3: 5.0
  acceleration_fall_rate_limit_m_s3: 10.0
  filter_alpha: 0.6
  update_hz: 100.0
```

Candidate latency/jitter quay về cap 2.5 sau khi `cap275` làm gust, 5 N,
overshoot và jitter xấu hơn. Fast phase được rút còn 0.8 s để feedforward
lên sớm; Kd giảm và tau D tăng để chặn nhiễu đạo hàm.

## 14. Chất lượng PI đã xác nhận và PID đang chờ xác nhận

Campaign PI `strong_wind_aegis_pi04_01`, 18 paired scenario:

| Scope active | Baseline RMS | Pipeline RMS | Cải thiện | Wins |
|---|---:|---:|---:|---:|
| Tất cả | 1.084 m/s | 0.770 m/s | 28.968% | 18/18 |
| 5 N | 0.516 m/s | 0.338 m/s | 34.435% | 6/6 |
| 10 N | 1.024 m/s | 0.680 m/s | 33.620% | 6/6 |
| 15 N | 1.487 m/s | 1.097 m/s | 26.255% | 6/6 |
| Gust | 1.254 m/s | 0.976 m/s | 22.199% | 6/6 |
| Ramp | 1.025 m/s | 0.732 m/s | 28.576% | 6/6 |
| Steady | 1.104 m/s | 0.757 m/s | 31.472% | 6/6 |

Acceptance cho paired run PID:

- active pipeline RMS thấp hơn PI04 `0.7702 m/s`;
- không giảm wins dưới 18/18 nếu không có lý do rõ;
- peak, signed overshoot và settling time phải tốt hơn PI04;
- gust pipeline RMS không cao hơn `0.9758 m/s`;
- 15 N pipeline RMS không cao hơn `1.0965 m/s`;
- không tăng hard saturation/position drift;
- baseline và pipeline phải dùng cùng file scenario; runner kiểm tra
  SHA256 `632c0559ce7520be75d93cfb09b11c36bb10cabe0bf135d7989795c30026e20a`.

## 15. Cấu trúc source

```text
3_AEGIS/aegis/
├── core.py                    # observer selection, confidence, PID, limiter
├── runtime_node.py            # ROS/PX4 integration và health gates
├── shadow_validate.py         # bag/runtime contract validation
├── comparison_visualizer.py   # paired metrics/report
├── live_response_plot.py      # Tkinter + Matplotlib runtime GUI
├── response_plot.py           # final interactive HTML
└── paired_response_plots.py   # PNG từng scenario
```

## Build và test

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aegis_control
source install/setup.bash
colcon test --packages-select aegis_control
colcon test-result --verbose
```
