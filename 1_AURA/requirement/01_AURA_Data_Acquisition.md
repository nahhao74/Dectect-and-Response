# AURA — Giai đoạn 1: Thu thập và Chuẩn hóa Dữ liệu

## 1. Mục tiêu

Tài liệu này hướng dẫn triển khai toàn bộ giai đoạn thu thập dữ liệu cho:

> **AURA — Adaptive UAV Wind Recognition and Attenuation**

Mục tiêu cuối cùng của giai đoạn này là tạo ra một bộ dữ liệu đủ chất lượng để:

1. Huấn luyện mô hình MIMO VARX.
2. Huấn luyện khối hiệu chỉnh phi tuyến CELU/Sigmoid.
3. Xây dựng residual nominal riêng cho Hover và Moving.
4. Tính mean, covariance và threshold cho detector.
5. Kiểm tra khả năng phân biệt giữa:
   - Không gió.
   - Gió yếu kéo dài.
   - Gust mạnh.
   - Thay đổi lệnh điều khiển.
   - Sai số cảm biến hoặc dữ liệu không hợp lệ.

Giai đoạn này chỉ hoàn tất khi dữ liệu:

- Đúng timestamp.
- Đủ số lượng.
- Đủ độ đa dạng.
- Không bị thiếu các tín hiệu bắt buộc.
- Có thể tái tạo lại đúng trạng thái bay.
- Có nhãn điều kiện thử nghiệm rõ ràng.
- Có báo cáo chất lượng dữ liệu.

---

# 2. Phạm vi dữ liệu của AURA

AURA chỉ xử lý chuyển động ngang:

\[
\mathbf v_{xy}
=
\begin{bmatrix}
v_x\\
v_y
\end{bmatrix}
\]

Hai trạng thái hoạt động:

1. **Hover**  
   UAV được lệnh giữ vận tốc ngang gần bằng 0.

2. **Moving**  
   UAV bám lệnh điều khiển tức thời:

\[
\mathbf v_{\mathrm{ref},k}
=
\begin{bmatrix}
v_{x,\mathrm{ref},k}\\
v_{y,\mathrm{ref},k}
\end{bmatrix}
\]

Không giả định có quỹ đạo từ điểm hiện tại đến đích.

---

# 3. Chính sách phiên bản

## 3.1. Không tạo các phiên bản nhỏ

Không sử dụng:

```text
dataset_v1
dataset_v1_1
dataset_v1_2
dataset_final
dataset_final_new
dataset_final_latest
```

Chỉ sử dụng một thư mục dữ liệu chính:

```text
data/current/
```

Mỗi lần tái tạo dữ liệu:

1. Xóa nội dung đầu ra cũ.
2. Chạy lại pipeline xử lý.
3. Ghi đè toàn bộ.
4. Sinh lại manifest và báo cáo.
5. Lưu Git commit hoặc hash của code, không tạo thêm thư mục phiên bản nhỏ.

## 3.2. Dữ liệu thô không ghi đè

Phân biệt:

```text
data/raw/       # dữ liệu gốc, chỉ đọc
data/current/   # dữ liệu đã xử lý, được ghi đè
```

Dữ liệu thô phải bất biến.

Dữ liệu đã xử lý được tái tạo hoàn toàn từ:

- Raw data.
- Configuration.
- Processing code.

---

# 4. Cấu trúc thư mục

```text
aura/
├── config/
│   ├── data_collection.yaml
│   ├── signal_map.yaml
│   └── quality_thresholds.yaml
│
├── data/
│   ├── raw/
│   │   ├── hover/
│   │   ├── moving/
│   │   └── metadata/
│   │
│   └── current/
│       ├── train/
│       ├── validation/
│       ├── test/
│       ├── statistics/
│       ├── manifests/
│       └── reports/
│
├── src/
│   └── data_pipeline/
│       ├── loader.py
│       ├── synchronizer.py
│       ├── validator.py
│       ├── cleaner.py
│       ├── segmenter.py
│       ├── labeler.py
│       ├── splitter.py
│       └── exporter.py
│
├── tests/
│   └── data_pipeline/
│
└── scripts/
    ├── collect_data.py
    ├── build_dataset.py
    └── inspect_dataset.py
```

---

# 5. Danh sách tín hiệu bắt buộc

## 5.1. Nhóm lệnh điều khiển

Bắt buộc:

```text
timestamp_command
vx_ref
vy_ref
```

Khuyến nghị thêm:

```text
ax_ref
ay_ref
yaw_ref
yaw_rate_ref
control_mode
offboard_active
```

## 5.2. Nhóm trạng thái vận tốc

Bắt buộc:

```text
timestamp_velocity
vx_meas
vy_meas
```

Khuyến nghị thêm:

```text
vz_meas
velocity_variance_x
velocity_variance_y
velocity_valid
```

## 5.3. Nhóm attitude và động lực học

Bắt buộc hoặc rất khuyến nghị:

```text
timestamp_attitude
roll
pitch
yaw
```

Nên có:

```text
roll_rate
pitch_rate
yaw_rate
ax_meas
ay_meas
az_meas
thrust_setpoint
thrust_actual nếu có
```

## 5.4. Nhóm vị trí

Dùng để kiểm chứng Hover:

```text
timestamp_position
px
py
pz
position_variance_x
position_variance_y
position_valid
```

## 5.5. Nhóm trạng thái hệ thống

Bắt buộc:

```text
armed
landed
takeoff_phase
landing_phase
failsafe
sensor_reset
estimator_reset
actuator_saturation
tilt_saturation
thrust_saturation
```

## 5.6. Nhóm nhãn thử nghiệm

Bắt buộc trong dữ liệu huấn luyện/kiểm chứng:

```text
experiment_id
flight_id
segment_id
mode_label
wind_condition
wind_direction
wind_level
command_pattern
payload_level
battery_level
indoor_outdoor
operator_note
```

---

# 6. Tần số dữ liệu

## 6.1. Tần số thu thập gốc

| Tín hiệu | Tần số yêu cầu |
|---|---:|
| IMU | 200–250 Hz hoặc native |
| Attitude | 100–250 Hz |
| Angular rate | 100–250 Hz |
| Velocity | 50–100 Hz |
| Position | 20–100 Hz |
| Command | 50–100 Hz |
| Thrust/control | 100–250 Hz |
| System flags | Event-driven hoặc ≥50 Hz |
| Wind reference ngoài | 20–100 Hz nếu có |

## 6.2. Tần số dataset chuẩn

Dataset dùng cho AURA:

\[
f_s = 100\text{ Hz}
\]

\[
T_s = 10\text{ ms}
\]

Nếu nguồn velocity chỉ có 50 Hz:

- Dataset chính phải ghi rõ 50 Hz.
- Không lặp một mẫu velocity hai lần.
- Không xem dữ liệu nội suy là hai phép đo độc lập.
- Có thể xây dựng model 50 Hz thay vì ép lên 100 Hz.

## 6.3. Điều kiện lựa chọn 100 Hz

Chỉ dùng 100 Hz khi:

```text
velocity_new_sample_rate >= 80 Hz
timestamp ổn định
missing rate thấp
state age đáp ứng
CPU/log bandwidth đáp ứng
```

Nếu không đạt, chuẩn hóa toàn bộ về 50 Hz.

---

# 7. Số lượng dữ liệu tối thiểu

## 7.1. Hover nominal không gió

Tối thiểu:

```text
30 phút dữ liệu usable
ít nhất 10 flight
ít nhất 3 mức pin
ít nhất 3 yaw khác nhau
```

Khuyến nghị:

```text
60–90 phút
20 flight trở lên
```

## 7.2. Moving nominal không gió

Tối thiểu:

```text
45 phút dữ liệu usable
ít nhất 15 flight
```

Phải chứa:

- Lệnh hằng.
- Step command.
- Ramp command.
- Đổi hướng.
- Dừng.
- Lệnh chéo.
- Biên độ thấp, trung bình, cao.

## 7.3. Gió có kiểm soát

Tối thiểu:

```text
mỗi hướng gió: 5 lần lặp
mỗi mức gió: 5 lần lặp
mỗi mode: Hover và Moving
```

Các hướng:

```text
+x
-x
+y
-y
chéo 45°
chéo 135°
chéo 225°
chéo 315°
```

Các mức:

```text
weak
medium
strong
gust
steady
ramp
direction_change
```

## 7.4. Tổng thời lượng mục tiêu

Khuyến nghị bộ dữ liệu đầu tiên:

| Nhóm | Thời lượng |
|---|---:|
| Hover nominal | 60 phút |
| Moving nominal | 90 phút |
| Hover wind | 60 phút |
| Moving wind | 90 phút |
| Transient/edge cases | 30 phút |
| Tổng | khoảng 5.5 giờ usable |

Dữ liệu usable không tính:

- Takeoff.
- Landing.
- Sensor reset.
- Communication failure.
- Flight mất ổn định.
- Log hỏng.

---

# 8. Thiết kế kịch bản thu dữ liệu

## Step 1 — Khóa cấu hình hệ thống

### Việc cần làm

- Khóa firmware PX4.
- Khóa controller gains.
- Khóa mass/payload cấu hình.
- Khóa sensor calibration.
- Khóa sampling rate.
- Khóa VARX input candidates.
- Khóa hệ tọa độ.

### Phải đạt

```text
Không thay đổi controller trong cùng một dataset
Không thay pin/cánh/motor mà không ghi metadata
Không trộn ENU và NED
Không trộn body frame và world frame
```

### Trạng thái tiến độ

- [ ] Firmware được ghi lại.
- [ ] PX4 parameters được export.
- [ ] Khối lượng UAV được đo.
- [ ] Payload được ghi.
- [ ] Hệ tọa độ được xác nhận.
- [ ] Tất cả timestamp được xác nhận cùng clock domain.

---

## Step 2 — Kiểm tra logging

### Việc cần làm

- Xác minh đủ topic.
- Xác minh timestamp.
- Kiểm tra tốc độ topic.
- Kiểm tra log không mất mẫu.
- Kiểm tra dung lượng ghi.

### Phải đạt

```text
Mất mẫu velocity < 1%
Mất mẫu command < 1%
Timestamp không đảo ngược
Không có duplicate timestamp bất thường
Không có NaN/Inf
```

### Trạng thái tiến độ

- [ ] Đã chạy bench test 10 phút.
- [ ] Đã đo tần số thực từng tín hiệu.
- [ ] Đã kiểm tra missing samples.
- [ ] Đã kiểm tra timestamp skew.
- [ ] Đã kiểm tra dung lượng log.

---

## Step 3 — Thu Hover nominal

### Kịch bản

- Hover không gió.
- Nhiều yaw.
- Nhiều vị trí trong vùng thử.
- Nhiều mức pin.
- Nhiều lần cất cánh độc lập.

### Phải đạt

```text
v_ref_xy gần 0
không có command transient
không saturation
position estimator ổn định
không có wind source chủ động
```

### Trạng thái tiến độ

- [ ] Đủ thời lượng tối thiểu.
- [ ] Đủ số flight.
- [ ] Đủ yaw conditions.
- [ ] Đủ battery levels.
- [ ] Dữ liệu được review thủ công.

---

## Step 4 — Thu Moving nominal

### Kịch bản lệnh

```text
constant vx
constant vy
diagonal command
step increase
step decrease
direction reversal
90-degree command change
stop-to-hover
hover-to-moving
```

### Phải đạt

```text
Không có gió chủ động
Command timestamp rõ
Không actuator saturation kéo dài
Có đủ command transient
```

### Trạng thái tiến độ

- [ ] Đủ command patterns.
- [ ] Đủ biên độ.
- [ ] Đủ hướng.
- [ ] Đủ số flight.
- [ ] Đủ thời lượng.

---

## Step 5 — Thu dữ liệu gió Hover

### Kịch bản

- Gió từng hướng.
- Gió nhiều mức.
- Gust ngắn.
- Gió hằng.
- Gió đổi hướng.

### Phải đạt

```text
Wind source có metadata
Thời điểm bật/tắt gió được ghi
Không đổi controller
Không đổi payload giữa các lần thử nếu không ghi rõ
```

### Trạng thái tiến độ

- [ ] Đủ 8 hướng.
- [ ] Đủ weak/medium/strong.
- [ ] Đủ gust/steady.
- [ ] Đủ số lần lặp.
- [ ] Có video hoặc log sự kiện tham chiếu.

---

## Step 6 — Thu dữ liệu gió Moving

### Kịch bản

Kết hợp:

```text
constant command + crosswind
constant command + headwind
constant command + tailwind
step command + gust
direction change + crosswind
stop command + persistent wind
```

### Phải đạt

- Lệnh tức thời được log đầy đủ.
- Không dùng quỹ đạo tương lai.
- Gió và command event không bị nhầm timestamp.
- Có điều kiện command transient không gió để đối chiếu.

### Trạng thái tiến độ

- [ ] Đủ các tổ hợp command–wind chính.
- [ ] Có baseline tương ứng.
- [ ] Có lặp lại.
- [ ] Không có log lỗi.

---



# 9. Đồng bộ dữ liệu

## 9.1. State snapshot

Tạo snapshot:

```python
StateSnapshot(
    timestamp,
    command,
    velocity,
    attitude,
    acceleration,
    thrust,
    system_flags,
)
```

## 9.2. Giới hạn thời gian

```text
command-state skew < 10 ms
velocity age < 15 ms
attitude age < 10 ms
IMU age < 5–10 ms
```

## 9.3. Quy tắc nội suy

Cho phép:

- Linear interpolation cho attitude/position.
- Zero-order hold cho command.
- Không nội suy qua sensor reset.
- Không nội suy qua gap lớn.

Không cho phép:

- Nhân bản velocity sample rồi coi là dữ liệu mới.
- Nội suy qua gap > 50 ms.
- Gộp dữ liệu khác clock mà không đồng bộ.

---

# 10. Làm sạch dữ liệu

## 10.1. Loại bỏ

Loại bỏ mẫu khi:

```text
NaN/Inf
timestamp invalid
estimator invalid
sensor reset
takeoff/landing transient
actuator saturation ngoài mục tiêu
missing critical field
```

## 10.2. Không tự động loại bỏ residual lớn

Residual lớn có thể là gió thật.

Chỉ loại khi có bằng chứng:

- Sensor fault.
- Timestamp error.
- Log corruption.
- Physical impossibility.

## 10.3. Outlier

Dùng physical bounds:

```text
|vx| <= giới hạn UAV
|vy| <= giới hạn UAV
|ax| <= giới hạn vật lý
|roll|, |pitch| <= miền vận hành
```

Không dùng z-score đơn giản để xóa mọi giá trị lớn.

---

# 11. Phân đoạn dữ liệu

Mỗi segment phải thuần nhất về mục đích:

```text
HOVER_NOMINAL
MOVING_NOMINAL
HOVER_WIND
MOVING_WIND
COMMAND_TRANSIENT
EDGE_CASE
INVALID
```

Độ dài segment tối thiểu:

```text
nominal steady: ≥ 5 s
gust: cho phép ngắn hơn
command transient: từ trước sự kiện 1–2 s đến sau sự kiện 3–5 s
```

---

# 12. Chia train/validation/test

Không chia ngẫu nhiên theo từng sample.

Phải chia theo:

```text
flight_id
experiment_id
day/session
```

Khuyến nghị:

```text
Train: 60%
Validation: 20%
Test: 20%
```

Test set phải chứa:

- Flight chưa xuất hiện trong train.
- Session khác.
- Một số yaw/payload/battery khác.
- Wind condition chưa xuất hiện hoàn toàn hoặc tổ hợp mới.

---

# 13. Báo cáo chất lượng dữ liệu

Bắt buộc sinh:

```text
data/current/reports/data_quality_report.md
```

Nội dung:

- Tổng số flight.
- Tổng thời lượng.
- Tỷ lệ missing.
- Tần số thực tế.
- Timestamp skew.
- Số segment.
- Phân bố mode.
- Phân bố command.
- Phân bố wind.
- Phân bố payload.
- Tỷ lệ invalid.
- Danh sách file bị loại.

---

# 14. Tiêu chí hoàn tất giai đoạn

Giai đoạn thu dữ liệu chỉ được đánh dấu hoàn tất khi:

- [ ] Có đủ tín hiệu bắt buộc.
- [ ] Có đủ Hover nominal.
- [ ] Có đủ Moving nominal.
- [ ] Có dữ liệu wind cho cả hai mode.
- [ ] Có command transient không gió.
- [ ] Có edge cases.
- [ ] Tần số thực được xác minh.
- [ ] Timestamp skew đạt yêu cầu.
- [ ] Missing rate đạt yêu cầu.
- [ ] Train/validation/test tách theo flight.
- [ ] Có manifest.
- [ ] Có data-quality report.
- [ ] Dataset được tái tạo bằng một lệnh duy nhất.
- [ ] Không có thư mục phiên bản nhỏ.
- [ ] `data/current/` đã ghi đè thành công.

---

# 15. Lệnh triển khai chuẩn

```bash
python scripts/build_dataset.py \
    --config config/data_collection.yaml \
    --input data/raw \
    --output data/current \
    --overwrite
```

Nếu không có `--overwrite`, script phải từ chối chạy để tránh trộn dữ liệu cũ và mới.

---

# 16. Definition of Done

> Bộ dữ liệu AURA được xem là sẵn sàng khi một người khác có thể lấy raw data, chạy đúng một lệnh, tái tạo toàn bộ dataset hiện tại, nhận được cùng manifest, cùng thống kê, cùng split và cùng báo cáo chất lượng mà không cần chỉnh sửa thủ công.
