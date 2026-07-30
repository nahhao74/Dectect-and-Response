# Detect and Respond Module

Pipeline ROS 2 cho UAV Sparrow 6CAM: AURA phát hiện gió, WISE ước lượng nhiễu
và AEGIS sinh gia tốc bù để PX4 bám vận tốc tốt hơn.

```text
PX4 + velocity reference
        |
        v
 AURA: wind detection + confidence
        |
        v
 WISE: disturbance estimate NED
        |
        v
 AEGIS: feed-forward + velocity damping + safety limits
        |
        v
 Collector chèn acceleration vào TrajectorySetpoint của PX4
```

| Stage | Package | Tài liệu |
|---|---|---|
| AURA | `aura_data_acquisition` | [1_AURA/README.md](1_AURA/README.md) |
| WISE | `wise_observer` | [2_WISE/README.md](2_WISE/README.md) |
| AEGIS | `aegis_control` | [3_AEGIS/README.md](3_AEGIS/README.md) |

Checkpoint hiện tại là `random-xy-v1`, chỉ đánh giá `vx`, `vy`, `vx_vy` và
không dùng map corridor. Xem [PIPELINE_STATUS.md](PIPELINE_STATUS.md).

## 1. Clone đúng vị trí

```bash
mkdir -p ~/px4_ros2_ws
cd ~/px4_ros2_ws
git clone https://github.com/nahhao74/Dectect-and-Response.git \
  Detect_and_Respond_Module
cd Detect_and_Respond_Module
```

PX4-Autopilot phải tồn tại và đã build SITL với model `sparrow_6cam`. ROS 2
Jazzy, Gazebo Harmonic, `px4_msgs`, `ros_gz_*`, NumPy, PyYAML, Matplotlib và
Tkinter phải có sẵn trên máy.

## 2. Cấu hình duy nhất

Mọi tham số runtime nằm trong [config/pipeline_runtime.yaml](config/pipeline_runtime.yaml).
Sau khi clone, tối thiểu sửa:

```yaml
paths:
  workspace_root: /home/<user>/px4_ros2_ws
  px4_root: /home/<user>/PX4-Autopilot
```

Các nhóm cấu hình:

| Nhóm | Điều khiển |
|---|---|
| `paths`, `network` | workspace, PX4, runtime directory, ROS domain và DDS agent |
| `runtime` | mode, profile, stage, scenario và campaign HOVER tham chiếu |
| `simulation.vehicle/rates` | model, khối lượng, độ cao và tần số collection |
| `simulation.wind` | giới hạn và override lực/hướng gió |
| `simulation.strong_wind_test` | mức lực, seed, turbulence dọc/ngang và moment do lệch tâm áp |
| `simulation.capability_test` | lực cực đại, thời gian tăng, hướng và ngưỡng dừng bài test giữ vị trí |
| `simulation.motion` | override `vx`, `vy`, yaw-rate và thời lượng scenario |
| `simulation.collection/safety` | timeout, recenter và safety envelope |
| `simulation.visualization` | Gazebo GUI, Tk plot, RViz và refresh period |
| `aura` | mode manager và detector HOVER/MOVING |
| `wise` | HGDO, UIO, drag và moving calibration |
| `aegis` | gains, confidence, observer gates và acceleration limits |

Giá trị `null` trong `simulation.wind` hoặc `simulation.motion` giữ nguyên giá
trị riêng của từng scenario. Đặt số cụ thể sẽ ghi đè mọi scenario trong
campaign mới. Baseline và pipeline vẫn nhận cùng snapshot đã ghi đè.

Kiểm tra schema/range mà không chạy ROS:

```bash
python3 scripts/pipeline_config.py --check
```

Loader tạo một AURA collection config tạm tại
`/tmp/detect_response_aura_collection.yaml`; người dùng không cần chỉnh file
tạm này.

## 3. Build ROS 2 packages

```bash
cd ~/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  aura_data_acquisition wise_observer aegis_control
source install/setup.bash
```

Cảnh báo stale hook `px4_lut_uav/.../pythonpath_develop.sh` không thuộc pipeline
này nếu ba package trên vẫn build thành công.

## 4. Preflight

```bash
cd ~/px4_ros2_ws/Detect_and_Respond_Module
source /opt/ros/jazzy/setup.bash
source ~/px4_ros2_ws/install/setup.bash
eval "$(python3 scripts/pipeline_config.py)"

ros2 run aura_data_acquisition aura_preflight \
  --config "$AURA_COLLECTION_CONFIG" \
  --scenario-dir "$PIPELINE_SCENARIO_DIR" \
  --profile "$PIPELINE_PROFILE"
```

Chỉ chạy campaign khi kết quả là `AURA_PREFLIGHT_PASS`.

## 5. Chạy paired baseline/pipeline

Tên campaign phải mới vì `1_AURA/data/raw/` là immutable:

```bash
cd ~/px4_ros2_ws/Detect_and_Respond_Module
scripts/run_full_pipeline_comparison.sh \
  --moving-only random_xy_<ten_moi>
```

Theo config mặc định, Gazebo và Tkinter plot mở trực tiếp, RViz tắt. CLI có thể
ghi đè GUI mà không sửa YAML:

```text
--gazebo / --no-gazebo
--plot   / --no-plot
--rviz   / --no-rviz
--visual-only             chỉ dựng lại report/ảnh từ campaign đã có
```

Ví dụ không mở GUI:

```bash
scripts/run_full_pipeline_comparison.sh \
  --moving-only --no-gazebo --no-plot --no-rviz random_xy_headless_01
```

## 6. Ví dụ thay đổi mô phỏng

Một lực 1.5 N theo hướng trái body-FLU và lệnh bay chéo cố định:

```yaml
simulation:
  wind:
    force_override_n: 1.5
    direction_override_deg: 90.0
    maximum_force_n: 3.0
  motion:
    vx_override_m_s: 0.5
    vy_override_m_s: 0.5
    yaw_rate_override_rad_s: 0.0
    settle_override_s: 3.0
    evaluate_override_s: 12.0
    recovery_override_s: 4.0
```

Quy ước body FLU: `+vx` tiến, `-vx` lùi, `+vy` trái, `-vy` phải. Hướng gió
`0°` là tiến, `90°` là trái. State và disturbance runtime dùng NED.

## 7. Đo giới hạn giữ vị trí và bão hòa motor

Bài test chẩn đoán này không dùng map corridor và không đưa dữ liệu bão hòa
vào tập train. Nó giữ `vx=vy=yaw_rate=0`, tăng liên tục lực ngang đến trần 35 N theo
4 hướng body-FLU, đồng thời chạy cùng điều kiện trên UAV A và B:

```bash
cd ~/px4_ros2_ws/Detect_and_Respond_Module
bash scripts/run_hover_wind_capability.sh --gazebo hover_capability_motor_01
```

Collector chuyển sang recovery ngay khi allocator không còn thực hiện được
setpoint hoặc motor headroom xuống dưới ngưỡng. Sai lệch vị trí 8 m là hàng
rào dự phòng cho campaign đo motor; muốn đo giới hạn bám vị trí chặt, đổi
`position_error_threshold_m` về 0.75 m. Báo cáo được lưu tại:

```text
1_AURA/artifacts/current/reports/<campaign>_capability_report.json
```

Mã 1/2 là bằng chứng bão hòa allocator/motor; mã 3 chỉ kết luận drone mất khả
năng giữ vị trí trước khi telemetry xác nhận bão hòa. Nếu không có mã dừng,
giới hạn của hướng đó được báo là `>=35 N`, không suy diễn cao hơn trần đã test.

Riêng campaign này đặt `MPC_TILTMAX_AIR=60°` để giới hạn nghiêng mặc định
45° không làm drone trôi trước khi motor đạt giới hạn. Khi campaign kết thúc,
PX4 SITL bị dừng; cấu hình các campaign bình thường không bị thay đổi.

## 8. Kết quả paired baseline/pipeline

```text
1_AURA/data/raw/<campaign>_moving_baseline/
1_AURA/data/raw/<campaign>_moving_pipeline/
3_AEGIS/artifacts/current/reports/<campaign>_comparison_report.json
3_AEGIS/artifacts/current/reports/<campaign>_response.html
3_AEGIS/artifacts/current/reports/<campaign>_paired_response_plots/*.png
```

Tkinter hiển thị force, velocity reference/measured và velocity error trong
lúc chạy. Sau cùng, mỗi scenario có một ảnh paired baseline/pipeline.

## 9. Dừng pipeline

```bash
scripts/stop_pipeline.sh
```

Checkpoint hiện tại cải thiện velocity RMS 8.746% trên toàn cửa sổ và 17.709%
khi gió active. Position endpoint RMS vẫn khoảng 2.03 m; chưa tuyên bố đạt
position tracking.
