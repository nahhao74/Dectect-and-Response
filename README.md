# Detect and Respond Module

Pipeline ROS 2 giúp UAV nhận biết gió, ước lượng nhiễu và bù gia tốc khi bay
`vx`, `vy` hoặc kết hợp `vx_vy`.

## Vai trò các stage

```text
PX4 state + velocity reference
             |
             v
 AURA -- phát hiện gió, confidence và data quality
             |
             v
 WISE -- ước lượng disturbance NED bằng HGDO/UIO
             |
             v
 AEGIS -- tạo acceleration feed-forward + velocity damping
             |
             v
 PX4 giữ nguyên velocity setpoint và thực thi lệnh bù
```

| Stage | ROS 2 package | Vai trò |
|---|---|---|
| [AURA](1_AURA/README.md) | `aura_data_acquisition` | Thu thập dữ liệu, tạo scenario và phát hiện gió runtime |
| [WISE](2_WISE/README.md) | `wise_observer` | Ước lượng vector nhiễu theo NED |
| [AEGIS](3_AEGIS/README.md) | `aegis_control` | Sinh lệnh bù có giới hạn và tạo báo cáo/biểu đồ |

Checkpoint hiện tại là `random-xy-v1`; thông số, kết quả và checksum nằm trong
[PIPELINE_STATUS.md](PIPELINE_STATUS.md). Checkpoint này không dùng map corridor.

## Cấu trúc repository

```text
Detect_and_Respond_Module/
├── 1_AURA/                 # detection, acquisition và scenario
├── 2_WISE/                 # disturbance observers
├── 3_AEGIS/                # compensation, validation và visualization
├── config/
│   └── pipeline_runtime.yaml
├── scripts/
│   ├── pipeline_config.py
│   ├── run_full_pipeline_comparison.sh
│   └── stop_pipeline.sh
└── PIPELINE_STATUS.md       # checkpoint đã khóa
```

`1_AURA/data/raw/` chứa campaign bất biến. Không sửa hoặc xóa thủ công.

## Chuẩn bị và build

Chạy từ workspace `/home/nahhao74/px4_ros2_ws`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  aura_data_acquisition wise_observer aegis_control
source install/setup.bash
```

Kiểm tra config:

```bash
cd ~/px4_ros2_ws/Detect_and_Respond_Module
python3 scripts/pipeline_config.py --check
```

## Chạy paired comparison có Gazebo và biểu đồ Tkinter

Mỗi tên campaign chỉ được dùng một lần vì raw data là immutable:

```bash
cd ~/px4_ros2_ws/Detect_and_Respond_Module

PIPELINE_COMPARE_MOVING_SCENARIOS="$PWD/1_AURA/artifacts/current/random_xy_shadow_scenarios_04" \
scripts/run_full_pipeline_comparison.sh \
  --moving-only --gazebo --plot --no-rviz <campaign_moi>
```

Runner lần lượt chạy baseline và pipeline trên cùng scenario. Tkinter hiển thị
runtime; cuối campaign tạo comparison JSON, HTML và 12 ảnh paired PNG tại:

```text
3_AEGIS/artifacts/current/reports/
```

Tạo lại report/ảnh từ campaign đã có mà không chạy Gazebo:

```bash
PIPELINE_COMPARE_MOVING_SCENARIOS="$PWD/1_AURA/artifacts/current/random_xy_shadow_scenarios_04" \
scripts/run_full_pipeline_comparison.sh \
  --visual-only --moving-only --plot --no-rviz <campaign_da_co>
```

Dừng toàn bộ process pipeline:

```bash
scripts/stop_pipeline.sh
```

## Quy ước chuyển động

- `+vx`: tiến, `-vx`: lùi.
- `+vy`: trái, `-vy`: phải.
- `vx_vy`: chuyển động chéo.
- Lực scenario dùng body FLU; trạng thái và disturbance runtime dùng NED.
- Scenario paired giữ cùng lực, hướng, vehicle và spawn cho baseline/pipeline.

## Giới hạn checkpoint

`random-xy-v1` đã xác nhận cải thiện velocity response. Sai số vị trí XY vẫn
tích lũy khoảng 2 m tại cuối hành trình, vì vậy chưa tuyên bố đạt position
tracking.
