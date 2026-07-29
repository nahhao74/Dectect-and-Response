# WISE — Wind Inference via State Estimation

WISE là stage ước lượng: tái tạo lumped horizontal disturbance theo NED từ
velocity, attitude, motor command và nominal vehicle dynamics. WISE không phát
hiện gió độc lập và không xuất lệnh điều khiển.

ROS 2 package: `wise_observer`; runtime executable: `wise_shadow`.

## Cấu trúc

```text
2_WISE/
├── wise/
│   ├── dynamics.py          # motor model + nominal acceleration NED
│   ├── hgdo.py              # high-gain disturbance observer
│   ├── uio.py               # augmented unknown-input observer
│   ├── runtime_node.py      # chạy song song HGDO/UIO ở 100 Hz
│   ├── moving_replay.py     # drag/baseline/output calibration
│   ├── *_replay.py          # offline tuning
│   ├── shadow_validate.py   # runtime validation
│   └── acceptance.py        # acceptance aggregation
├── artifacts/current/reports/
├── requirement/
└── tests/
```

## Thuật toán

Nominal dynamics tính gia tốc ngang từ motor command, attitude và linear drag:

```text
a_measured = a_nominal(motors, attitude, velocity) + disturbance
```

### HGDO

HGDO cập nhật velocity estimate và disturbance state từ velocity innovation:

```text
velocity_gain    = alpha_1 / epsilon
disturbance_gain = alpha_2 / epsilon²
```

Output đi qua norm limit, rate limit và startup ramp. Epsilon nhỏ cho đáp ứng
nhanh hơn nhưng nhạy noise hơn.

### UIO

UIO dùng observer rời rạc mở rộng với pole:

```text
pole = exp(-bandwidth * dt)
gains = (2 * (1 - pole), (1 - pole)² / dt)
```

Ở MOVING, output được trừ baseline học lúc AURA báo không có gió, rồi nhân
`output_gain`. Baseline đóng băng khi `wind_active=true` để không hấp thụ nhiễu.
Runtime tính cả HGDO và UIO; AEGIS mặc định chọn HGDO cho HOVER, UIO cho MOVING.

## Input topics

| Topic | Kiểu dữ liệu | Vai trò |
|---|---|---|
| `/<uav>/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | velocity XY NED và validity |
| `/<uav>/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | quaternion để quay thrust sang NED |
| `/<uav>/fmu/out/actuator_motors` | `px4_msgs/ActuatorMotors` | bốn motor controls |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | armed gate |
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | MOVING mode, valid và baseline freeze gate |

PX4 topics dùng best-effort/volatile depth 20. Input position, attitude và motor
phải mới hơn `maximum_input_age_s`; vehicle phải armed và XY state hợp lệ.

## Output topics

| Topic | Kiểu dữ liệu | Frame/Tần số |
|---|---|---|
| `/<uav>/wise/hgdo/disturbance_ned` | `geometry_msgs/Vector3Stamped` | `frame_id=ned`, 100 Hz |
| `/<uav>/wise/uio/disturbance_ned` | `geometry_msgs/Vector3Stamped` | `frame_id=ned`, 100 Hz |
| `/<uav>/wise/diagnostics` | `diagnostic_msgs/DiagnosticArray` | khoảng 10 Hz |

Vector output dùng `x=north`, `y=east`, `z=0`, đơn vị m/s².
Diagnostics chứa `hgdo/uio_valid`, quality, saturation, execution time,
observer disagreement và `compensation_enabled=false`.

Nếu input stale, disarmed hoặc AURA MOVING invalid, observer reset và chỉ phát
diagnostics WARN; estimate không hợp lệ không được publish.

## Tham số

Tất cả nằm tại `../config/pipeline_runtime.yaml`:

- `wise.update_hz`, `wise.maximum_input_age_s`.
- `wise.<mode>.hgdo`: epsilon, alpha, innovation/disturbance/rate limits, ramp.
- `wise.<mode>.uio`: bandwidth, disturbance/rate limits, ramp.
- `wise.moving.drag_xy_s_inv`.
- `wise.moving.*.baseline_tau_s/output_gain` và `moving.calibration`.

## Chất lượng hiện tại

HOVER runtime shadow PASS:

| Observer | UAV A RMSE | UAV B RMSE | Event recall | Runtime p99 |
|---|---:|---:|---:|---:|
| HGDO | 0.115 m/s² | 0.072 m/s² | 100% | 0.014–0.019 ms |
| UIO | 0.114 m/s² | 0.071 m/s² | 100% | 0.010–0.013 ms |

HOVER chọn HGDO tạm thời vì latency tốt hơn khi accuracy gần tương đương. Với
lực yếu 0.5 N, direction error UAV A từng đạt 31.7°, nên disturbance không nên
được diễn giải là hướng gió tuyệt đối chính xác.

MOVING runtime shadow PASS ở 100 Hz. UIO có median event latency khoảng
160–165 ms và direction-error median 2.5–3.3°. Active-vector RMSE khoảng
0.341–0.356 m/s² trước scale calibration. Không có deadline miss 10 ms; p99
execution của mỗi observer nhỏ hơn 0.017 ms.

## Build/test độc lập

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wise_observer
source install/setup.bash
colcon test --packages-select wise_observer
```
