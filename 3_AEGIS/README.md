# AEGIS

Adaptive External-force Guidance and Integration System là stage điều khiển
cuối. AEGIS nhận detection từ AURA và disturbance estimate từ WISE, sau đó
sinh acceleration feed-forward có giới hạn để PX4 bám velocity reference tốt
hơn khi có gió.

ROS 2 package: `aegis_control`.

## Cấu trúc

```text
3_AEGIS/
├── aegis/
│   ├── core.py                    # compensation, gates và safety limits
│   ├── runtime_node.py            # ROS 2 runtime node
│   ├── shadow_validate.py         # validation runtime
│   ├── comparison_visualizer.py   # paired metrics và report JSON
│   ├── live_response_plot.py      # Tkinter/Matplotlib runtime GUI
│   ├── response_plot.py           # HTML response report
│   └── paired_response_plots.py   # một PNG cho mỗi scenario
├── config/                        # RViz và cấu hình visualization
├── tests/                         # core, runtime và plot tests
├── requirement/                   # yêu cầu và acceptance criteria
├── artifacts/current/reports/     # report/ảnh hiện tại
├── package.xml
└── setup.py
```

Các file corridor cũ chỉ được giữ làm lịch sử; checkpoint `random-xy-v1`
không sử dụng corridor.

## Luồng bù MOVING

```text
a_observer = -confidence * moving_gain * disturbance_ned
a_damping  = feedback_gain * (velocity_reference - velocity_measured)
a_command  = safety_limit_and_filter(a_observer + a_damping)
```

AEGIS giữ nguyên velocity setpoint. Nó chỉ bổ sung acceleration feed-forward
sau khi detection, observer, state và safety gates hợp lệ.

## Entry point ROS 2

| Lệnh | Chức năng |
|---|---|
| `aegis_shadow` | Chạy compensation runtime |
| `aegis_validate_shadow` | Kiểm tra output compensation |

Các công cụ report/GUI được runner gốc gọi trực tiếp từ `aegis/*.py`.

## Build và test

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aegis_control
source install/setup.bash
colcon test --packages-select aegis_control
colcon test-result --verbose
```

## Output

- Runtime: `/<vehicle>/aegis/compensation_shadow_ned`.
- Comparison JSON và HTML: `artifacts/current/reports/`.
- Tkinter hiển thị force, velocity reference/measured và velocity error.
- Sau paired campaign, `paired_response_plots.py` lưu 12 ảnh scenario PNG.

Checkpoint hiện tại xác nhận velocity response tốt hơn baseline nhưng position
tracking vẫn còn drift tích lũy; xem `../PIPELINE_STATUS.md`.
