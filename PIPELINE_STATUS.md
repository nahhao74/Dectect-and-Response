# Trạng thái pipeline Detect and Respond

Ngày cập nhật: 2026-07-29

## Trạng thái tổng thể

```text
Lệnh RL (vx, vy) + trạng thái PX4
                 |
                 v
 AURA: phát hiện gió, confidence, quality
                 |
                 v
 WISE: ước lượng nhiễu NED
                 |
                 v
 AEGIS: feed-forward ngược nhiễu + velocity damping
                 |
                 v
 TrajectorySetpoint(velocity giữ nguyên, acceleration được bù)
                 |
                 v
             PX4 controller
```

| Mode | AURA | WISE | AEGIS | Bằng chứng closed-loop |
|---|---|---|---|---|
| HOVER | PASS, đã khóa | PASS, HGDO | PASS | Persistent wind cải thiện RMS **14.028%**, thắng 14/16 |
| MOVING | PASS, tách biệt HOVER | PASS, UIO | PASS có giới hạn tailwind | Crosswind gain-1.2 PASS **50.376%**; headwind PASS **16.646%** |

Checkpoint MOVING theo trục dọc ban đầu chưa đạt. Sau khi khóa yaw corridor và
tăng riêng `moving_gain` lên `1.2`, headwind đạt gate; tailwind vẫn an toàn
nhưng chưa đạt gate hiệu quả.

Mô phỏng không xét pin. Không sửa thông số vật lý hoặc file model `sparrow_6cam`/PX4/Gazebo. Raw campaign trong `1_AURA/data/raw/` là immutable.

## Contract runtime hiện tại

### Input

- Lệnh vận tốc từ RL: `vx`, `vy`.
- Vị trí, vận tốc, attitude, trạng thái PX4 và actuator/control allocator.
- IMU nhanh và context mode `HOVER`/`MOVING`.

### Output

- AURA: `wind_active`, `confidence`, mode và data quality.
- WISE: `disturbance_ned` (m/s², NED).
- AEGIS: `compensation_shadow_ned` (m/s², NED).
- Collector giữ nguyên velocity setpoint của RL và chèn compensation vào `TrajectorySetpoint.acceleration`.

AEGIS không xuất một `vx, vy` mới. Nó tạo gia tốc feed-forward để PX4 bám velocity setpoint tốt hơn khi có gió.

## Cấu trúc theo mode

### HOVER — đã khóa

- AURA: detector hai tốc độ, gồm evidence nhanh và persistent.
- WISE: HGDO.
- AEGIS: bù ngược nhiễu với `hover_gain: 0.3` và các giới hạn an toàn hiện có.
- Không dùng velocity-feedback mới của MOVING.

### MOVING — cấu trúc hiện tại

- AURA: detector MOVING riêng; không dùng hoặc ghi đè tham số HOVER.
- WISE: UIO, có baseline/drag calibration và đóng băng baseline khi AURA báo gió.
- AEGIS dùng hai thành phần:

```text
a_observer = -effective_confidence * moving_gain * disturbance_ned
a_damping  = moving_velocity_feedback_gain * (v_reference - v_measured)
a_command  = limit_and_filter(a_observer + a_damping)
```

- `a_damping` chỉ hoạt động trong MOVING khi AURA, observer, state và safety gates hợp lệ.
- Cả trục dọc và ngang NED đều được bù; không chỉ bù phương ngang.
- Tổng lệnh vẫn đi qua axis limit, norm limit, rate limit, lọc và ramp-to-zero.
- Adapter corridor `sparrow_visual_flu` ánh xạ `vx` thành hướng tiến trực quan của UAV.

Các giá trị đang khóa trong `config/pipeline_runtime.yaml`:

```yaml
aegis:
  maximum_compensation_m_s2: 0.5
  hover_gain: 0.3
  moving_gain: 1.2
  moving_fast_gain: 0.4
  moving_fast_duration_s: 1.5
  moving_rearm_clear_s: 1.0
  moving_binary_confidence: false
  moving_confidence_exponent: 0.25
  moving_velocity_feedback_gain_s_inv: 0.5
```

## Nguyên nhân các lần MOVING chưa ổn định

1. AURA confidence nhỏ làm feed-forward bị thu nhỏ quá mức. Đã dùng phép biến đổi mềm `confidence^0.25`; binary confidence bị loại vì gắt và thiếu ổn định.
2. Baseline và pipeline từng bắt đầu ở lateral offset khác nhau. Corridor hiện giữ position tại NED `[0, 0]` trong 6 giây trước khi chuyển sang MOVING và chỉ bật gió sau khi evaluation bắt đầu 2 giây.
3. Feed-forward từ UIO đúng hướng nhưng không tự dập sai số vận tốc tích lũy dưới gust cùng chiều. Đã thêm velocity-error damping `0.5 s^-1`.
4. Validator cũ đo initial state ngay tại transition position→velocity nên từng báo FAIL giả. Gate hiện đo cửa sổ `0.25–0.05 s` ngay trước gió đầu tiên.
5. Cross-track error so với corrected reference có thể khó diễn giải vì reference giữ ngang thay đổi theo vị trí. Metric vật lý chính cho chống gió ngang là lateral velocity RMS; metric cũ vẫn giữ để chẩn đoán.

Run 17, trước velocity damping, đã xác nhận vấn đề: overall velocity tốt hơn 3.705% nhưng lateral velocity xấu hơn 16.678% và clearance giảm 0.0919 m. Direction của observer đúng khoảng 98.8%, nên lỗi không phải dấu UIO mà là thiếu damping.

## Kết quả xác nhận

### HOVER

Artifact: `3_AEGIS/artifacts/current/reports/full_pipeline_effectiveness_01_comparison_report.json`

| Phạm vi | Baseline RMS | Pipeline RMS | Cải thiện | Wins |
|---|---:|---:|---:|---:|
| Persistent wind | 0.164306 m | 0.141257 m | **14.028%** | 14/16 |
| Tất cả wind | 0.144167 m | 0.126417 m | **12.312%** | 17/24 |
| Steady | 0.169605 m | 0.143469 m | **15.410%** | 8/8 |
| Ramp | 0.158827 m | 0.139009 m | **12.477%** | 6/8 |

### MOVING corridor — run 18, checkpoint được chấp nhận

Artifact: `3_AEGIS/artifacts/current/reports/moving_corridor_18_report.json`

| Metric | Baseline | Pipeline | Thay đổi |
|---|---:|---:|---:|
| Minimum wall clearance | 0.5551 m | 0.6545 m | **+0.0994 m** |
| Velocity error RMS | 0.15316 m/s | 0.13844 m/s | **+9.609%** |
| Cross-track reference error RMS | 0.04691 m/s | 0.04084 m/s | **+12.941%** |
| Lateral velocity RMS | 0.06972 m/s | 0.04395 m/s | **+36.958%** |
| Horizontal acceleration RMS | 0.64232 m/s² | 0.63080 m/s² | giảm nhẹ |
| Longitudinal progress | 9.6463 m | 10.1120 m | +0.4657 m |

Cả hai case không chạm tường, không hard saturation và đạt cuối corridor. Initial lateral state trước gió cũng hợp lệ: baseline `0.0075 m / 0.0018 m/s`, pipeline `0.0311 m / 0.0008 m/s`.

Kết quả cuối: `AEGIS_MOVING_CORRIDOR_PASS`. Regression sau sửa validator: `27 passed`. AURA suite gần nhất: `84 passed, 2 warnings`.

### MOVING longitudinal — run moving_along_01, chưa đạt

Artifact: `3_AEGIS/artifacts/current/reports/moving_along_01_report.json`

| Metric | Baseline | Pipeline | Thay đổi |
|---|---:|---:|---:|
| Velocity error RMS | 0.13876 m/s | 0.14152 m/s | **-1.991%** |
| Along-track velocity error RMS | 0.13783 m/s | 0.14062 m/s | **-2.022%** |
| Minimum wall clearance | 0.7168 m | 0.7586 m | +0.0418 m |
| Longitudinal progress | 10.4166 m | 10.0318 m | -0.3848 m |
| Hard saturation | 0% | 0% | không đổi |

UIO estimate theo trục dọc tương quan đúng với gia tốc gió (`0.959`) và
compensation tương quan ngược gió (`-0.941`). Vì vậy đây không phải lỗi dấu;
cấu hình hiện tại chưa đủ hiệu quả cho gust dọc đổi chiều. Baseline cũng vượt
gate initial lateral offset (`0.0787 m > 0.05 m`), nhưng pipeline vẫn không đạt
gate hiệu quả độc lập nên không chạy lại để tìm một initial state thuận lợi.
Kết quả cuối: `AEGIS_MOVING_ALONG_WIND_FAIL`.

### MOVING directional — gain 1.2

Artifacts:

- `3_AEGIS/artifacts/current/reports/moving_headwind_04_report.json`
- `3_AEGIS/artifacts/current/reports/moving_tailwind_01_report.json`
- `3_AEGIS/artifacts/current/reports/moving_cross_gain12_01_report.json`

| Scenario | Along-track | Lateral velocity | Clearance | Kết quả |
|---|---:|---:|---:|---|
| Headwind steady | **+16.646%** | +22.223% | +0.0677 m | PASS |
| Tailwind steady | +1.806% | +4.174% | -0.0448 m | FAIL hiệu quả, vẫn an toàn |
| Crosswind gust | +0.256% | **+50.376%** | +0.0885 m | PASS |

Gain `1.2` được khóa vì đạt cả headwind và crosswind mà không hard saturation.
Tailwind baseline đã được gió hỗ trợ và có steady-window error thấp; không tăng
gain thêm để ép một paired run vượt gate.

## Gate corridor hiện tại

- Không chạm tường.
- Progress tối thiểu 8 m.
- Velocity error và wall clearance không xấu hơn baseline.
- Lateral velocity phải cải thiện ít nhất 20%.
- Không hard saturation.
- Horizontal acceleration RMS không vượt 1.05 lần baseline.
- Initial lateral offset ≤ 0.05 m và lateral speed ≤ 0.03 m/s trong cửa sổ pre-wind.

Theo yêu cầu vận hành hiện tại, một checkpoint chỉ dùng một paired run baseline/pipeline; không tự chạy lặp nhiều lần.

## Giới hạn và hướng tiếp theo

- MOVING crosswind corridor đã PASS, nhưng đây là một paired run; chưa phải bằng chứng thống kê trên nhiều seed.
- Crosswind ngẫu nhiên và headwind persistent đã PASS với gain khóa `1.2`.
- Tailwind persistent an toàn nhưng chưa đạt mục tiêu cải thiện 15%; đây là giới hạn còn lại của MOVING directional acceptance.
- Không thay đổi HOVER khi tiếp tục kiểm chứng MOVING.
- Bước hợp lý tiếp theo là một paired scenario dọc hướng bay để xác nhận bù phương trước/sau; không tune thêm nếu test đó đã đạt gate.
- Các soak/fault-injection rộng hơn vẫn cần nếu mục tiêu là tuyên bố hoàn tất toàn bộ acceptance của Stage 3 ngoài phạm vi Gazebo corridor.

## Vận hành

Config chung: `config/pipeline_runtime.yaml`.

```bash
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module
python3 scripts/pipeline_config.py --check
```

Runner phải dừng các process AURA/WISE/AEGIS/rosbag cũ trước mỗi case. Cảnh báo stale hook `px4_lut_uav/.../pythonpath_develop.sh` không phải lỗi của pipeline hiện tại.
