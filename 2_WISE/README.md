# WISE — Ước lượng vector disturbance

WISE là tầng observer. Nó trả lời câu hỏi:

> Ngoài gia tốc mà motor, attitude và drag nominal giải thích được, drone đang
> chịu thêm bao nhiêu gia tốc ngang theo NED?

Output WISE là `d_hat = [d_N, d_E]` theo đơn vị `m/s²`. Đây là **lumped
disturbance acceleration**: gió là nguồn chính trong test, nhưng output cũng có
thể chứa sai số motor model, drag model, mass, attitude, timing và sensor bias.
Nó không phải phép đo gió khí động học độc lập.

WISE không quyết định lúc nào được bù và không ghi trực tiếp vào PX4. AURA cho
biết context gió; AEGIS chọn estimate, kiểm tra an toàn và tạo lệnh bù.

ROS 2 package: `wise_observer`. Runtime: `wise_shadow`.

## Trạng thái thuật toán

| Thành phần | Đang chạy live | Vai trò |
|---|---:|---|
| Nominal motor/attitude/drag model | Có | Dự đoán gia tốc không gió |
| HGDO | Có | Observer chính hiện tại cho MOVING |
| UIO | Có | Chạy song song để chẩn đoán/so sánh |
| Moving baseline calibration | Có | Trừ bias nominal khi AURA báo không gió |
| Linear-drag fitting | Không | Fit offline từ nominal MOVING dataset |
| Strong-wind grid replay | Không | Tune và kiểm chứng 5/10/15 N |

## Luồng xử lý runtime

```text
ActuatorMotors ──► motor speed dynamics ──► thrust
VehicleAttitude ──────────────────────────► rotate FRD → NED
VehicleLocalPosition.velocity ────────────► linear drag
                                             │
                                             ▼
                                nominal acceleration a_nom
                                             │
VehicleLocalPosition.velocity ──────────────┼─────────────┐
                                             ▼             ▼
                                           HGDO           UIO
                                             │             │
AURA wind_active ──► baseline learn/freeze ─┴──────┬──────┘
                                                    ▼
                              disturbance vectors + diagnostics
```

Runtime chạy ở 100 Hz (`dt=0.01 s`). Cả HGDO và UIO đều chạy; cấu hình AEGIS
MOVING hiện chọn HGDO và `allow_backup=false`.

## 1. Mô hình động lực học nominal

WISE cần dự đoán drone sẽ tăng tốc thế nào nếu không có disturbance.

### 1.1 Motor command thành tốc độ rotor

Mỗi motor command `u_i` được clamp về `[0,1]`, rồi đổi tuyến tính sang target
angular speed:

```text
omega_target,i = omega_min + clamp(u_i,0,1)(omega_max - omega_min)
```

Thông số Sparrow hiện tại:

```text
mass                 = 2.3 kg
omega_min            = 150 rad/s
omega_max            = 1000 rad/s
motor_constant       = 9.524614025935312e-6
motor_tau_up         = 0.0125 s
motor_tau_down       = 0.025 s
```

Rotor không đổi tốc độ tức thời. Mỗi chu kỳ:

```text
alpha = 1 - exp(-dt/tau)
omega_i <- omega_i + alpha(omega_target,i - omega_i)
```

Tau tăng/giảm khác nhau để mô phỏng motor spool-up và spool-down.

### 1.2 Từ rotor speed thành thrust và gia tốc NED

```text
T = motor_constant × sum(omega_i²)
a_thrust_body_FRD = [0, 0, -T/m]
a_thrust_NED      = R_body_to_NED(roll,pitch,yaw) a_thrust_body_FRD
```

Trong MOVING, model trừ linear drag:

```text
a_nom,xy = a_thrust_NED,xy - drag_xy × velocity_NED,xy
```

`drag_xy_s_inv=1.0601694155773649` được fit offline trên dữ liệu MOVING không
gió. HOVER hiện dùng drag bằng 0.

### 1.3 Giới hạn của nominal model

Model hiện không chứa đầy đủ aerodynamics, rotor inflow, ground effect, battery
sag hoặc mass thay đổi. Vì vậy WISE estimate là phần chênh lệch tổng hợp, không
nên đổi trực tiếp sang “wind speed m/s”. Với mass cố định 2.3 kg chỉ có thể
ước lượng lực tương đương:

```text
F_equivalent_N ≈ 2.3 × norm(d_hat)_m_s2
```

## 2. HGDO — High-Gain Disturbance Observer

HGDO giữ hai vector state:

```text
v_hat : velocity dự đoán [m/s]
d_hat : disturbance acceleration dự đoán [m/s²]
```

Tại mỗi sample mới:

```text
innovation e = v_measured - v_hat
```

Innovation bị giới hạn norm bởi `innovation_limit_m_s=0.5` để một outlier vận
tốc không đẩy observer quá mạnh.

Hai gain:

```text
l1 = alpha_1 / epsilon
l2 = alpha_2 / epsilon²
```

Update Euler rời rạc theo từng trục:

```text
v_hat <- v_hat + dt(a_nom + d_hat + l1 e)
d_hat <- d_hat + dt(l2 e)
```

Cấu hình MOVING hiện tại:

```yaml
epsilon: 0.020
alpha_1: 2.0
alpha_2: 1.0
innovation_limit_m_s: 0.5
disturbance_limit_m_s2: 8.0
disturbance_rate_limit_m_s3: 60.0
startup_ramp_s: 0.25
```

Với epsilon nhỏ, `l1` và đặc biệt `l2` lớn; disturbance hội tụ nhanh nhưng
noise/model mismatch cũng bị khuếch đại. Đây là trade-off chính của HGDO.

### 2.1 Ba lớp giới hạn HGDO

Sau state update:

1. Norm `d_hat` bị cap ở 8 m/s².
2. Trong 0.25 s đầu, output nhân startup ramp 0→1.
3. Thay đổi output mỗi chu kỳ bị cap bởi `60 × dt = 0.6 m/s²`.

Các lớp này ngăn jump lớn nhưng đóng góp vào response latency.

## 3. UIO — Unknown Input Observer

UIO cũng giữ `v_hat` và `d_hat`, nhưng gain được tạo từ bandwidth:

```text
p        = exp(-bandwidth × dt)
delta    = 1 - p
L_v      = 2 delta
L_d      = delta² / dt
```

Mỗi chu kỳ:

```text
v_pred = v_hat + dt(a_nom + d_hat)
e      = v_measured - v_pred

v_hat <- v_pred + L_v e
d_hat <- d_hat + L_d e
```

Sau đó UIO dùng disturbance norm limit, startup ramp và rate limit giống ý
tưởng HGDO. Runtime class có tên `LipschitzUnknownInputObserver`, nhưng comment
source ghi nominal model hiện có `gamma=0`; không nên hiểu đây là một nonlinear
Lipschitz model đầy đủ đang được nhận dạng online.

UIO MOVING hiện vẫn được publish, nhưng không phải observer điều khiển chính.
Strong-wind replay trước tune cho thấy UIO overestimate biên độ nhiều hơn HGDO.

## 4. Baseline calibration trong MOVING

Ngay cả khi không gió, observer vẫn có thể báo một vector nhỏ do model bias.
WISE giữ baseline riêng cho HGDO/UIO.

Trước khi update baseline:

```text
residual = estimate - baseline
```

Khi AURA báo **không có gió**, và residual nằm trong gate hoặc vẫn trong
baseline warmup:

```text
alpha = 1 - exp(-dt / baseline_tau)
baseline <- baseline + alpha(estimate - baseline)
```

Output:

```text
calibrated = output_gain × (estimate - baseline)
```

Khi `wind_active=true`, baseline đóng băng. Nếu vẫn học trong gió, baseline sẽ
hấp thụ disturbance thật và output sẽ tụt dần về 0 — đó là lý do AURA context
được đưa vào WISE.

Cấu hình HGDO MOVING:

```yaml
baseline_tau_s: 0.1
baseline_warmup_s: 1.0
baseline_residual_gate_m_s2: 0.20
output_gain: 1.0
```

## 5. Quality, valid và saturated

Ba khái niệm này khác nhau.

### `valid`

Observer chỉ `valid=true` sau khi startup ramp đạt 1, tức sau khoảng 0.25 s.
Nếu input không finite, observer trả quality 0 và valid false.

### `saturated`

HGDO đánh dấu saturated nếu bất kỳ điều nào xảy ra:

- innovation bị cap;
- disturbance state bị cap;
- output bị rate-limit.

UIO không có innovation limiter riêng nên saturated gồm output cap/rate limit.
Vì rate-limit cũng tính là saturation, `saturation_fraction` là chỉ báo observer
đang bị giới hạn động học, không chỉ là đã chạm trần 8 m/s².

### `quality`

```text
quality = startup_ramp × 1.0   nếu không saturated
quality = startup_ramp × 0.5   nếu saturated
```

Sau startup:

- quality 1.0: valid và không limiter nào hoạt động;
- quality 0.5: valid nhưng đang bị giới hạn;
- quality 0: input lỗi;
- trong 0.25 s đầu: quality tăng theo ramp, valid vẫn false.

Quality không phải probability estimate đúng. AEGIS dùng nó như hệ số trust.

## 6. Tại sao WISE có độ trễ khoảng 185 ms?

WISE không có wind sensor. Gió phải làm động học thật lệch khỏi nominal model:

```text
gió → velocity bắt đầu lệch → innovation xuất hiện → d_hat tăng
```

Độ trễ gồm:

- quán tính vật lý của drone;
- nhịp VehicleLocalPosition và vòng update 100 Hz;
- observer state cần tích lũy innovation;
- startup/rate/output limit;
- định nghĩa latency trong replay: thời điểm estimate đạt tỷ lệ yêu cầu so với
  disturbance thật.

Median khoảng 185 ms là response latency của observer/plant theo metric replay,
không phải ROS vận chuyển message chậm 185 ms.

## 7. Input validity và reset

WISE yêu cầu:

- position, attitude, motor data mới hơn `maximum_input_age_s=0.05`;
- status mới hơn 2 s;
- `xy_valid` và `v_xy_valid`;
- vehicle armed;
- bốn motor command finite và không âm;
- với MOVING, AURA message fresh, mode đúng MOVING và AURA `valid=true`.

Timestamp position đảo ngược làm observer reset. Input stale/disarmed cũng reset;
disarm reset cả moving calibration.

## 8. ROS topics và kiểu dữ liệu

Input:

| Topic | Kiểu | Trường dùng |
|---|---|---|
| `/<uav>/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | `vx`, `vy`, `xy_valid`, `v_xy_valid`, timestamp |
| `/<uav>/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | quaternion `q` |
| `/<uav>/fmu/out/actuator_motors` | `px4_msgs/ActuatorMotors` | `control[0:4]` |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | arming state |
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | mode, wind_active, valid; MOVING only |

Output:

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/<uav>/wise/hgdo/disturbance_ned` | `geometry_msgs/Vector3Stamped` | calibrated HGDO X/Y, frame `ned`, 100 Hz khi valid |
| `/<uav>/wise/uio/disturbance_ned` | `geometry_msgs/Vector3Stamped` | calibrated UIO X/Y, frame `ned`, 100 Hz khi valid |
| `/<uav>/wise/diagnostics` | `diagnostic_msgs/DiagnosticArray` | khoảng 10 Hz |

Diagnostic keys:

| Key | Ý nghĩa |
|---|---|
| `mode` | HOVER/MOVING runtime instance |
| `valid` | hiện source dùng `hgdo.valid AND uio.valid` cho status tổng |
| `hgdo_valid`, `uio_valid` | validity từng observer |
| `hgdo_quality`, `uio_quality` | trust theo startup/limiter |
| `hgdo_saturated`, `uio_saturated` | limiter đang tác động |
| `observer_disagreement_m_s2` | norm chênh lệch hai calibrated estimate |
| `execution_ms` | tổng runtime hai observer |
| `compensation_enabled` | luôn false trong WISE; WISE không điều khiển |

AEGIS đọc validity/quality của observer được chọn, không dùng output `valid`
tổng để ép HGDO phụ thuộc UIO.

## 9. Chất lượng strong-wind hiện tại

HGDO đã tune trên 18 scenario MOVING 5/10/15 N:

| Metric | Kết quả |
|---|---:|
| Event recall | 18/18 |
| Overall vector RMSE | 0.316 m/s² |
| RMSE 5 N | 0.173 m/s² |
| RMSE 10 N | 0.299 m/s² |
| RMSE 15 N | 0.425 m/s² |
| Direction error median | 0.775° |
| Latency median | 184.99 ms |
| Nominal noise RMS | 0.0477 m/s² |
| Saturation fraction | 0.81% |

Estimate projection ratio quanh 1.11–1.13 cho thấy HGDO hiện hơi overestimate
biên độ khoảng 11–13% trong replay, nhưng thấp hơn đáng kể hai cấu hình cũ:

- HGDO cũ overall RMSE: `0.703 m/s²`;
- UIO cũ overall RMSE: `1.525 m/s²`.

## 10. Những gì WISE chưa làm

- Không đo wind speed/direction trong air mass.
- Không tách gió khỏi mọi model mismatch.
- Không dự đoán disturbance tương lai.
- Không tự chọn lệnh bù.
- Không dùng VARX của AURA; VARX hiện thuộc nhánh nhận dạng nominal/detector
  offline của AURA.

Nếu cần giảm latency tiếp, phải so các phương án trên cùng replay: tăng HGDO
gain, tăng rate limit, thêm predictor hoặc fusion với IMU. Mỗi thay đổi phải
giữ noise RMS, saturation fraction và direction error trong acceptance.

## 11. Cấu trúc source

```text
2_WISE/wise/
├── dynamics.py             # motor, thrust, FRD→NED, drag
├── hgdo.py                 # High-Gain Disturbance Observer
├── uio.py                  # Unknown Input Observer
├── runtime_node.py         # input gates, observers, ROS publish
├── moving_replay.py        # drag và baseline/output calibration
├── hgdo_replay.py          # replay metrics/tuning
├── uio_replay.py           # UIO tuning
├── strong_wind_replay.py   # grid tune 5/10/15 N
├── observer_compare.py     # HGDO/UIO comparison
└── shadow_validate.py      # bag/runtime validation
```

Cấu hình vận hành nằm trong `../config/pipeline_runtime.yaml`, phần `wise`.

## Build và test

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wise_observer
source install/setup.bash
colcon test --packages-select wise_observer
colcon test-result --verbose
```
