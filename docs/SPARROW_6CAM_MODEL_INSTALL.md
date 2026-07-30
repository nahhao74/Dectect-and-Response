# Cài đặt mô hình Gazebo Sparrow 6CAM 2,3 kg

Tài liệu này mô tả đúng phiên bản Sparrow đang được pipeline AURA–WISE–AEGIS sử dụng. Mô hình dành cho Gazebo Harmonic và PX4 SITL, dùng airframe riêng thay vì airframe x500.

## 1. Các đường dẫn trên máy hiện tại

Mô hình Gazebo đang được nạp từ:

```text
/home/nahhao74/PX4-Autopilot/Tools/simulation/gz/models/sparrow_6cam
/home/nahhao74/PX4-Autopilot/Tools/simulation/gz/models/sparrow_6cam_base
```

Airframe PX4 nguồn:

```text
/home/nahhao74/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4013_gz_sparrow_6cam
/home/nahhao74/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4015_gz_sparrow_6cam_vision
```

Airframe được PX4 binary hiện tại đọc từ ROMFS đã build:

```text
/home/nahhao74/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4013_gz_sparrow_6cam
/home/nahhao74/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4015_gz_sparrow_6cam_vision
```

File đóng gói để gửi sang máy khác:

```text
/home/nahhao74/Downloads/sparrow_6cam_pipeline_current_2p3kg.tar.gz
```

Nên gửi file nén trên, không gửi riêng thư mục model trong PX4 hiện tại vì một số file ở đó là symbolic link tới ROS workspace của máy này.

## 2. Hợp đồng vật lý hiện tại

- Tổng khối lượng: `2.3 kg`.
- Khối lượng `base_link`: `2.235692307692308 kg`.
- Bốn rotor: `4 × 0.016076923076923075 kg`.
- Inertia thân: `Ixx=0.033944`, `Iyy=0.040254`, `Izz=0.049437`, `Iyz=-0.004663 kg·m²`.
- Rotor 0 và 1 quay CW; rotor 2 và 3 quay CCW.
- PX4 autostart: `4013` cho GPS/SITL thông thường, `4015` cho vision-only.
- Airframe dùng đúng vị trí rotor của Sparrow và đổi dấu trục Y từ Gazebo FLU sang PX4 FRD.
- `MPC_THR_HOVER=0.60`; `MC_ROLLRATE_P=MC_PITCHRATE_P=0.08`.

Quy ước lệnh của pipeline:

- `+vx`: tiến theo mũi hiển thị của Sparrow.
- `+vy`: ngang sang trái.
- `-vy`: ngang sang phải.
- `vz=0` và yaw rate bằng `0` trong các bài kiểm tra hiện tại.

Pipeline chuyển lệnh từ `sparrow_visual_flu` sang hệ thân PX4/NED trước khi publish `TrajectorySetpoint`.

## 3. Yêu cầu trên máy nhận

- Ubuntu có PX4 SITL và Gazebo Harmonic tương thích.
- PX4-Autopilot phải là một Git clone đầy đủ, không phải thư mục source bị mất `.git`.
- Nếu chạy toàn pipeline: ROS 2 Jazzy và workspace chứa AURA–WISE–AEGIS.

Không dùng `git init` trong một thư mục PX4 tải thiếu `.git`; thao tác đó không khôi phục submodule hoặc phiên bản PX4.

## 4. Cài từ file đóng gói

Giả sử file được tải về `~/Downloads` và PX4 nằm tại `~/PX4-Autopilot`:

```bash
set -e

PACKAGE=~/Downloads/sparrow_6cam_pipeline_current_2p3kg.tar.gz
PX4_ROOT=~/PX4-Autopilot
STAGING=$(mktemp -d /tmp/sparrow-install.XXXXXX)

tar -xzf "$PACKAGE" -C "$STAGING"

cp -a "$STAGING/models/sparrow_6cam" \
  "$PX4_ROOT/Tools/simulation/gz/models/"
cp -a "$STAGING/models/sparrow_6cam_base" \
  "$PX4_ROOT/Tools/simulation/gz/models/"

install -m 0644 "$STAGING/airframes/4013_gz_sparrow_6cam" \
  "$PX4_ROOT/ROMFS/px4fmu_common/init.d-posix/airframes/4013_gz_sparrow_6cam"
install -m 0644 "$STAGING/airframes/4015_gz_sparrow_6cam_vision" \
  "$PX4_ROOT/ROMFS/px4fmu_common/init.d-posix/airframes/4015_gz_sparrow_6cam_vision"

cd "$PX4_ROOT"
make px4_sitl_default
```

Sau khi build, xác nhận airframe đã được đưa vào ROMFS:

```bash
test -f ~/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4013_gz_sparrow_6cam
grep -q 'CA_ROTOR0_PX 0.21837' \
  ~/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4013_gz_sparrow_6cam
echo SPARROW_AIRFRAME_READY
```

## 5. Cấu hình pipeline AURA–WISE–AEGIS

`1_AURA/scripts/start_vehicle.sh` phải có giá trị mặc định:

```bash
PX4_AUTOSTART="${PX4_AUTOSTART:-4013}"
MODEL_NAME="${AURA_MODEL_NAME:-sparrow_6cam}"
PX4_MODEL="${PX4_MODEL:-gz_sparrow_6cam}"
```

Các scenario di chuyển mới phải chứa:

```yaml
command_frame: sparrow_visual_flu
```

Không dùng lại scenario được sinh trước khi sửa hệ trục, vì chúng có thể khiến `vx` không trùng hướng mũi hiển thị.

## 6. Kiểm tra nhanh trong repository pipeline

```bash
bash -lc '
set -e
cd ~/px4_ros2_ws/Detect_and_Respond_Module
source /opt/ros/jazzy/setup.bash
source ~/px4_ros2_ws/install/setup.bash
export PYTHONPATH="$PWD:$PWD/1_AURA:$PWD/2_WISE:$PWD/3_AEGIS:${PYTHONPATH:-}"

python3 -m pytest -q \
  1_AURA/tests/test_moving_command_frame.py \
  1_AURA/tests/test_scenarios.py
bash -n 1_AURA/scripts/start_vehicle.sh
'
```

Khi quan sát trong Gazebo, `vx>0` phải làm drone bay theo mũi, `vy>0` bay ngang trái, drone không lật lúc arm/takeoff và yaw không tự quay.

## 7. Lưu ý về bản vision

Airframe `4015` kế thừa `4013` rồi chuyển EKF sang visual odometry. Pipeline chống gió hiện tại dùng `4013`. Gói gửi đi giữ model màu nhưng không tự bật sáu camera fisheye nặng; chỉ dùng `4015` khi máy nhận thực sự có node VIO và cần kiểm thử vision-only.
