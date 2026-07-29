# WISE

Wind Inference via State Estimation là stage ước lượng nhiễu. WISE nhận trạng
thái động lực học cùng detection context từ AURA và xuất vector disturbance
theo hệ NED cho AEGIS.

ROS 2 package: `wise_observer`.

## Cấu trúc

```text
2_WISE/
├── wise/
│   ├── dynamics.py          # mô hình động lực học dùng bởi observer
│   ├── hgdo.py              # observer HOVER
│   ├── uio.py               # observer MOVING
│   ├── runtime_node.py      # ROS 2 runtime node
│   ├── *_replay.py          # tuning và replay offline
│   ├── shadow_validate.py   # validation output runtime
│   └── acceptance.py        # acceptance HOVER
├── tests/                   # unit và contract tests
├── requirement/             # yêu cầu và tiêu chí validation
├── package.xml
└── setup.py
```

## Observer hiện tại

| Mode | Observer | Output runtime |
|---|---|---|
| `HOVER` | HGDO | `/<vehicle>/wise/hgdo/disturbance_ned` |
| `MOVING` | UIO | `/<vehicle>/wise/uio/disturbance_ned` |

WISE chỉ ước lượng nhiễu; không trực tiếp thay đổi velocity hoặc acceleration
setpoint của PX4.

## Entry point chính

| Lệnh | Chức năng |
|---|---|
| `wise_shadow` | Chạy observer runtime |
| `wise_validate_shadow` | Kiểm tra runtime shadow output |
| `wise_tune_moving` | Replay/tune observer MOVING |
| `wise_accept_hover` | Acceptance HOVER |
| `wise_soak` | Soak benchmark |

## Build và test

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wise_observer
source install/setup.bash
colcon test --packages-select wise_observer
colcon test-result --verbose
```

## Contract với pipeline

- Input: vehicle state, IMU/control context và detection từ AURA.
- Output: disturbance estimate NED kèm observer-specific diagnostics.
- AEGIS chọn HGDO/UIO theo mode và áp dụng giới hạn an toàn trước khi bù.
