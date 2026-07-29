# AURA — Adaptive UAV Wind Recognition and Attenuation

AURA là stage phát hiện: thu dữ liệu PX4/Gazebo, xác định HOVER/MOVING và phát
hiện thời điểm UAV chịu gió. AURA không ước lượng vector lực và không tự sinh
lệnh bù.

ROS 2 package: `aura_data_acquisition`; runtime executable: `aura_runtime`.

## Cấu trúc

```text
1_AURA/
├── aura/
│   ├── combined_runtime_node.py  # ROS node HOVER/MOVING
│   ├── hover_runtime.py          # two-rate detector HOVER
│   ├── moving_runtime.py         # fast 2-of-3 detector MOVING
│   ├── mode_manager.py           # hysteresis mode selection
│   ├── varx.py                   # VARX model/offline support
│   └── interfaces.py             # internal typed contracts
├── aura_data_acquisition/
│   ├── collector.py              # PX4/Gazebo commands, logging, safety
│   ├── orchestrator.py           # campaign và immutable snapshot
│   ├── scenario_builder.py       # HOVER/MOVING/random-XY scenarios
│   ├── quality_monitor.py        # online fail-closed checks
│   └── dataset_*.py              # merge/validate raw data
├── config/                       # trained model và collection defaults
├── scenarios/                    # source scenario YAML
├── artifacts/current/            # frozen detector/model reports
├── data/raw/                     # immutable campaigns
└── tests/
```

## Thuật toán runtime

### Mode manager

Mode được suy ra từ loại `TrajectorySetpoint` và command speed, có hysteresis
`enter_samples/exit_samples`. Default: HOVER dưới 0.2 m/s, MOVING trên 0.3 m/s.

### HOVER detector

1. Lấy thay đổi gia tốc XY từ `SensorCombined`.
2. Whiten bằng mean/Cholesky đã học trong artifact.
3. Fast score là squared Mahalanobis norm.
4. Nhánh persistent tích lũy thay đổi attitude effort bằng decay/CUSUM.
5. Chỉ cho phép bù HOVER khi `wind_active` và `persistent_active` hợp lệ.

### MOVING detector

1. Whiten thay đổi gia tốc XY tương tự HOVER.
2. Giảm trọng số trong cửa sổ reference transition.
3. Xác nhận `2_of_3`: score lớn thứ hai trong ba mẫu gần nhất phải qua threshold.
4. Giữ alarm đến hết `clear_dwell_s` và phát confidence theo tỷ lệ score/threshold.

Learned mean/Cholesky vẫn nằm trong artifact vì là model state. Threshold,
warmup, dwell, mode hysteresis và transition filter được chỉnh tại config gốc.

## Input topics

Namespace là `uav_a` hoặc `uav_b`; PX4 topic có hậu tố version nếu message yêu
cầu. PX4 input dùng best-effort, volatile, depth 20.

| Topic | Kiểu dữ liệu | Trường sử dụng |
|---|---|---|
| `/<uav>/fmu/out/sensor_combined` | `px4_msgs/SensorCombined` | acceleration XY, timestamp |
| `/<uav>/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | position/velocity reference và mode hint |
| `/<uav>/fmu/out/vehicle_attitude_setpoint` | `px4_msgs/VehicleAttitudeSetpoint` | roll/pitch effort cho HOVER persistent detector |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | armed gate |

## Output topic

| Topic | Kiểu dữ liệu | Tần số |
|---|---|---:|
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | theo IMU, xấp xỉ 250 Hz |

`DiagnosticStatus.values` gồm:

| Key | Kiểu biểu diễn | Ý nghĩa |
|---|---|---|
| `timestamp_us` | integer string | sensor time |
| `mode` | `HOVER`/`MOVING` | mode đang active |
| `wind_active` | boolean string | gió được phát hiện |
| `persistent_active` | boolean string | evidence dài hạn HOVER |
| `confidence` | float string `[0,1]` | độ tin cậy detector |
| `data_quality` | float string | `1.0` hợp lệ, `0.0` fail-closed |
| `fast_score`, `persistent_score` | float string | score chẩn đoán |
| `reference_transition` | boolean string | command đang chuyển tiếp |
| `mode_age_s` | float string | thời gian trong mode |
| `valid` | boolean string | output đủ điều kiện dùng |

Khi disarmed, command stale, IMU invalid hoặc mode transition chưa ổn định,
AURA reset detector và phát `valid=false`, `wind_active=false`.

## Tham số

Chỉnh tại `../config/pipeline_runtime.yaml`:

- `aura.mode_manager`: mode thresholds và hysteresis.
- `aura.hover_detector`: fast/persistent detector.
- `aura.moving_detector`: 2-of-3 threshold, dwell và transition gate.
- `aura.hover_persistent_hold_max_s`: giới hạn giữ alarm HOVER.
- `simulation.*`: scenario, collection, safety và motion/wind overrides.

## Chất lượng hiện tại

| Metric Gazebo shadow | HOVER | MOVING |
|---|---:|---:|
| Event recall | 100% (12/12) | 100% (12/12) |
| Gust recall | 100% | 100% |
| False-alarm events sau boundary adjustment | 0 | 0 |
| Gust latency median | 3.25 ms | 7.87 ms |
| Precision | 99.66% | 92.71% |
| F1 | 99.50% | 86.00% |

HOVER raw boundary có một false alarm nhưng boundary-adjusted acceptance PASS.
MOVING median latency chung khoảng 205.6 ms vì ramp/steady xác nhận chậm hơn
gust. Cả hai report hiện tại đều PASS.

## Build/test độc lập

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash
colcon test --packages-select aura_data_acquisition
```
