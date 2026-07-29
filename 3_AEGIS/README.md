# AEGIS — Adaptive External-force Guidance and Integration System

AEGIS là stage quyết định và bù: kết hợp detection AURA, estimate WISE và PX4
health state để sinh horizontal acceleration compensation theo NED. Node AEGIS
không trực tiếp publish PX4 setpoint; collector lấy output hợp lệ và chèn vào
`TrajectorySetpoint.acceleration` trong paired pipeline.

ROS 2 package: `aegis_control`; runtime executable: `aegis_shadow`.

## Cấu trúc

```text
3_AEGIS/
├── aegis/
│   ├── core.py                    # observer selection, confidence, limits
│   ├── runtime_node.py            # ROS integration và health gates
│   ├── shadow_validate.py         # runtime contract validation
│   ├── comparison_visualizer.py   # paired metrics/report JSON
│   ├── live_response_plot.py      # Tkinter + Matplotlib runtime GUI
│   ├── response_plot.py           # final HTML
│   └── paired_response_plots.py   # một PNG mỗi scenario
├── config/                        # RViz/legacy visualization config
├── artifacts/current/reports/     # checkpoint report và ảnh
├── requirement/
└── tests/
```

Các file corridor được giữ làm lịch sử; checkpoint hiện tại không gọi chúng.

## Thuật toán compensation

### Observer selection

AEGIS kiểm tra freshness, quality, norm và disagreement của HGDO/UIO. Preferred
observer theo mode; backup chỉ dùng khi `allow_backup=true` và observer còn lại
hợp lệ.

### Confidence gate

```text
target = aura_confidence
       * aura_data_quality
       * observer_quality
       * observer_agreement
```

Target chỉ khác 0 khi đúng mode, có gió, AURA/WISE/PX4 hợp lệ, UAV armed,
offboard, không landed và allocator không hard-saturated. Confidence tăng/giảm
theo rate limit thay vì nhảy bậc.

### MOVING response

```text
a_observer = -effective_confidence * gain * disturbance_ned
a_damping  = feedback_gain * (velocity_reference - velocity_measured)
a_raw      = a_observer + a_damping
```

Trong 2.2 s đầu của một wind-active interval, gain 0.4 giảm over-response với
gust; sau đó chuyển sang gain 1.2. Clear liên tục 1.0 s mới rearm timer. Output
đi qua axis limit, norm limit, rate limit và low-pass filter.

Fallback state gồm `NORMAL`, `DEGRADED`, `RAMP_TO_ZERO` và
`PX4_NOMINAL_ONLY`. Mọi invalid/stale condition làm target về 0 an toàn.

## Input topics

| Topic | Kiểu dữ liệu | Vai trò |
|---|---|---|
| `/<uav>/aura/detection` | `diagnostic_msgs/DiagnosticArray` | mode, wind, confidence, quality |
| `/<uav>/wise/diagnostics` | `diagnostic_msgs/DiagnosticArray` | observer quality/validity |
| `/<uav>/wise/hgdo/disturbance_ned` | `geometry_msgs/Vector3Stamped` | HGDO estimate |
| `/<uav>/wise/uio/disturbance_ned` | `geometry_msgs/Vector3Stamped` | UIO estimate |
| `/<uav>/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | state validity và velocity measured |
| `/<uav>/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | MOVING velocity reference |
| `/<uav>/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | armed/offboard gates |
| `/<uav>/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | landed gate |
| `/<uav>/fmu/out/control_allocator_status` | `px4_msgs/ControlAllocatorStatus` | hard saturation gate |

## Output topics

| Topic | Kiểu dữ liệu | Frame/Tần số |
|---|---|---|
| `/<uav>/aegis/compensation_shadow_ned` | `geometry_msgs/Vector3Stamped` | `ned`, default 100 Hz |
| `/<uav>/aegis/diagnostics` | `diagnostic_msgs/DiagnosticArray` | default 100 Hz |

Compensation vector dùng m/s² với `z=0`. Diagnostics gồm selected observer,
selected disturbance, effective confidence, raw/limited compensation,
saturation, fallback state, validity và execution time.

## Tham số

Chỉnh tại `../config/pipeline_runtime.yaml`:

- `hover_gain`, `moving_gain`, `moving_fast_gain/duration`.
- confidence exponent/binary mode và velocity-feedback gain.
- observer quality/agreement/disagreement/norm/stale gates.
- confidence rise/fall rate.
- acceleration axis/norm/rate limits và `filter_alpha`.
- `maximum_compensation_m_s2`: hard cap tại collector khi chèn vào PX4.
- `update_hz` và `allow_backup`.

## Visualization và report

Tkinter runtime GUI đọc CSV đang ghi và hiển thị body-FLU force, `vx/vy`
reference/measured và velocity-error. Refresh period nằm trong
`simulation.visualization.live_plot_refresh_ms`. Sau paired run:

- `comparison_visualizer.py`: JSON metric tổng/by-axis/by-wind/active window.
- `response_plot.py`: HTML cho scenario xấu nhất.
- `paired_response_plots.py`: 12 PNG baseline/pipeline.

## Chất lượng hiện tại

Campaign `random_xy_tk_visual_paired_01`, 12 scenario cùng cảnh:

| Scope | Baseline RMS | Pipeline RMS | Cải thiện | Wins |
|---|---:|---:|---:|---:|
| Toàn MOVING | 0.245302 m/s | 0.223847 m/s | 8.746% | 11/12 |
| Gió active | 0.257704 m/s | 0.212066 m/s | 17.709% | 12/12 |
| Gust active | 0.276629 m/s | 0.251756 m/s | 8.991% | 4/4 |
| Ramp active | 0.253032 m/s | 0.210767 m/s | 16.703% | 4/4 |
| Steady active | 0.258132 m/s | 0.203295 m/s | 21.244% | 4/4 |

Giới hạn: position RMS chỉ cải thiện 6.33%; endpoint RMS pipeline còn 2.032 m.
AEGIS hiện được xác nhận cho velocity response, chưa phải position controller.

## Build/test độc lập

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aegis_control
source install/setup.bash
colcon test --packages-select aegis_control
```
