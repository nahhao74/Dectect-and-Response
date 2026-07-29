# AURA

Adaptive UAV Wind Recognition and Attenuation là stage đầu của pipeline. AURA
thu thập trạng thái PX4/Gazebo, quản lý scenario và phát hiện gió runtime để
phát `wind_active`, `confidence`, mode và data-quality status cho WISE/AEGIS.

ROS 2 package: `aura_data_acquisition`.

## Cấu trúc

```text
1_AURA/
├── aura/                    # detector, model VARX và runtime HOVER/MOVING
├── aura_data_acquisition/   # collector, orchestrator, validation và utilities
├── config/                  # collection, signal map, feature/model config
├── scenarios/               # scenario nguồn HOVER/MOVING
├── scripts/                 # quản lý PX4/Gazebo dual-UAV stack
├── tests/                   # pytest không phụ thuộc live Gazebo
├── docs/                    # kiến trúc và kết quả validation
├── artifacts/current/       # model, scenario sinh ra và report hiện tại
└── data/
    ├── raw/                 # campaign bất biến
    └── current/             # dataset rebuild hiện tại
```

## Entry point chính

| Lệnh | Chức năng |
|---|---|
| `aura_collect` | Chạy campaign và thu raw data |
| `aura_build_scenarios` | Sinh scenario YAML |
| `aura_runtime` | Detector runtime tự chọn HOVER/MOVING |
| `aura_validate_runtime` | Kiểm tra output runtime |
| `aura_preflight` | Kiểm tra điều kiện trước collection |
| `aura_self_check` | Kiểm tra cấu trúc package |
| `aura_rebuild` | Rebuild dataset từ raw campaign |

Danh sách đầy đủ nằm trong `setup.py`.

## Build và kiểm tra nhanh

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash

ros2 run aura_data_acquisition aura_self_check \
  --root "$PWD/Detect_and_Respond_Module/1_AURA"
ros2 run aura_data_acquisition aura_preflight --profile smoke
```

## Collection

```bash
ros2 run aura_data_acquisition aura_collect \
  --profile smoke --campaign-id <campaign_moi>
```

Không ghi đè hoặc xóa `data/raw/`. Dùng campaign ID mới cho mỗi lần chạy.

## Contract với stage sau

- Input: PX4 state, IMU, actuator/control allocation và motion context.
- Output: detection state, confidence, quality và mode `HOVER`/`MOVING`.
- AURA không sinh lệnh điều khiển bù; nhiệm vụ đó thuộc AEGIS.
