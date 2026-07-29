# Module 3 — AeroComp PX4 Runtime
## Mode-Aware Disturbance Compensation, Safety Management and PX4 Integration

### 1. Mục tiêu

**AeroComp PX4 Runtime** là module cuối cùng của pipeline, chịu trách nhiệm:

1. Chọn disturbance estimate đang được dùng.
2. Kết hợp estimate với confidence từ detector.
3. Tạo tín hiệu bù riêng cho Hover và Moving.
4. Áp dụng saturation, rate limit, stale-data protection và fallback.
5. Xuất setpoint tương thích với PX4.
6. Quản lý real-time scheduling, logging và watchdog.

Module này không huấn luyện VARX–CELU và không thiết kế observer.

---

## 2. Vai trò trong pipeline

```text
AeroDynaSense output
        +
AeroDisturb Observer output
        ↓
AeroComp PX4 Runtime
        ↓
PX4 setpoint interface
        ↓
PX4 cascaded controllers
```

---

## 3. Đầu vào

### Từ AeroDynaSense

```text
mode
wind_active
confidence
data_quality
residual
timestamp
```

### Từ AeroDisturb Observer Core

```text
HGDO estimate + validity + quality
UIO estimate + validity + quality
observer disagreement
timestamps
```

### Từ PX4/system

```text
current command
position setpoint nếu Hover
velocity setpoint nếu Moving
acceleration setpoint nếu có
armed
landed
failsafe state
actuator saturation
tilt limit
thrust limit
offboard status
```

---

## 4. Đầu ra

```text
selected_observer
selected_disturbance
raw_compensation
gated_compensation
limited_compensation
final_px4_setpoint
fallback_state
saturation_flags
runtime_health
timestamp_output
```

---

## 5. Tần số xử lý

| Thành phần | Tần số |
|---|---:|
| Compensation internal loop | 100 Hz |
| Observer selection | 100 Hz |
| Safety/validity checks | 100 Hz |
| PX4 output nội bộ uORB | 100 Hz |
| PX4 output qua ROS 2/MAVLink | 50 Hz mặc định |
| Watchdog | 50–100 Hz |
| Diagnostics | 10–20 Hz |
| Operational logging | 20–50 Hz |
| Experiment logging | 100 Hz bằng thread riêng |

---

## 6. Observer selection

Trong giai đoạn thử nghiệm:

```text
active_observer ∈ {NONE, HGDO, UIO}
```

Luật chọn:

```text
HGDO mode:
    dùng HGDO nếu valid
    nếu invalid và UIO valid → fallback tùy cấu hình
    nếu cả hai invalid → compensation ramp về 0

UIO mode:
    dùng UIO nếu valid
    nếu invalid và HGDO valid → fallback tùy cấu hình
    nếu cả hai invalid → compensation ramp về 0
```

Không tự động fusion khi chưa hoàn tất A/B test.

---

## 7. Confidence-gated compensation

Giả sử observer xuất gia tốc disturbance:

\[
\hat{\mathbf d}_{xy}
=
\begin{bmatrix}
\hat d_x\\
\hat d_y
\end{bmatrix}
\]

Tín hiệu bù thô:

\[
\mathbf a_{comp,raw}
=
-
g_k
K_{d,m}
\hat{\mathbf d}_{xy}
\]

Trong đó:

- \(g_k\): confidence detector.
- \(K_{d,m}\): gain theo mode.
- \(m\in\{H,M\}\).

Bổ sung quality:

\[
g_{effective}
=
g_k
\cdot
q_{data}
\cdot
q_{observer}
\cdot
q_{agreement}
\]

\[
\mathbf a_{comp,raw}
=
-
g_{effective}
K_{d,m}
\hat{\mathbf d}_{xy}
\]

---

## 8. Compensation cho Hover

Mục tiêu:

- Giữ position setpoint cố định.
- Không dịch chuyển điểm hover để “đuổi theo gió”.
- Bù disturbance bằng acceleration feedforward.

\[
\mathbf a_{sp}
=
\mathbf a_{PX4,position}
+
\mathbf a_{comp}
\]

Nếu giao diện chỉ có velocity:

\[
\mathbf v_{comp,k}
=
\lambda_H\mathbf v_{comp,k-1}
+
T_s\mathbf a_{comp,k}
\]

\[
\mathbf v_{cmd}
=
\mathbf v_{PX4,position}
+
\mathbf v_{comp}
\]

với:

\[
0<\lambda_H<1
\]

Acceleration feedforward vẫn là lựa chọn ưu tiên.

---

## 9. Compensation cho Moving

Moving là bám lệnh tức thời:

\[
\mathbf v_{\mathrm{ref},k}
=
\begin{bmatrix}
v_{x,ref,k}\\
v_{y,ref,k}
\end{bmatrix}
\]

Không có path planner hoặc trajectory horizon.

### Phương án ưu tiên

\[
\mathbf a_{sp,k}
=
\mathbf a_{nominal,k}
+
\mathbf a_{comp,k}
\]

### Nếu chỉ xuất velocity setpoint

\[
\mathbf v_{comp,k}
=
\lambda_M\mathbf v_{comp,k-1}
+
T_s\mathbf a_{comp,k}
\]

\[
\mathbf v_{cmd,k}
=
\mathbf v_{ref,k}
+
\mathbf v_{comp,k}
\]

Giới hạn:

\[
\|\mathbf v_{comp,k}\|
\le
v_{comp,max}
\]

---

## 10. Command-aligned compensation tùy chọn

Khi:

\[
\|\mathbf v_{ref}\|>v_\epsilon
\]

xây dựng:

\[
\mathbf e_\parallel
=
\frac{\mathbf v_{ref}}
{\|\mathbf v_{ref}\|}
\]

\[
\mathbf e_\perp
=
\begin{bmatrix}
-e_{\parallel,y}\\
e_{\parallel,x}
\end{bmatrix}
\]

Tách disturbance:

\[
d_\parallel
=
\mathbf e_\parallel^T\hat{\mathbf d}
\]

\[
d_\perp
=
\mathbf e_\perp^T\hat{\mathbf d}
\]

Luật bù:

\[
\mathbf a_{comp}
=
-
K_\parallel d_\parallel\mathbf e_\parallel
-
K_\perp d_\perp\mathbf e_\perp
\]

Có thể chọn:

\[
K_\perp>K_\parallel
\]

nếu ưu tiên không bị đẩy lệch hướng lệnh.

---

## 11. Saturation

Bắt buộc:

\[
\|\mathbf a_{comp}\|
\le a_{comp,max,m}
\]

và từng trục:

\[
|a_{comp,x}|\le a_{x,max}
\]

\[
|a_{comp,y}|\le a_{y,max}
\]

Giới hạn phải thấp hơn khả năng acceleration/tilt thực tế của UAV và chừa margin cho PX4 feedback controller.

---

## 12. Rate limiter

\[
\|\mathbf a_{comp,k}
-
\mathbf a_{comp,k-1}\|
\le
\dot a_{comp,max}T_s
\]

Mục tiêu:

- Tránh observer spike.
- Tránh command discontinuity.
- Không kích thích vòng attitude/rate.
- Không tạo bước nhảy thrust/tilt.

---

## 13. Output filtering

Chỉ dùng lọc độ trễ thấp:

\[
\mathbf a_{f,k}
=
\alpha\mathbf a_{comp,k}
+
(1-\alpha)\mathbf a_{f,k-1}
\]

Không dùng moving average dài.

Bộ lọc không được làm tổng latency vượt mục tiêu.

---

## 14. Stale-data protection

Observer output không được dùng nếu:

\[
t_{now}-t_{observer}
>
T_{stale,max}
\]

Khuyến nghị:

\[
T_{stale,max}=20\text{–}30\text{ ms}
\]

Khi stale:

1. Đánh dấu observer invalid.
2. Chuyển observer dự phòng nếu hợp lệ.
3. Nếu không có observer dự phòng, ramp compensation về 0.
4. Không giữ estimate cũ vô hạn.

---

## 15. Fallback state machine

```text
NORMAL_COMPENSATION
        |
        | observer invalid / quality thấp
        v
DEGRADED_COMPENSATION
        |
        | no valid observer
        v
RAMP_TO_ZERO
        |
        | compensation = 0
        v
PX4_NOMINAL_ONLY
```

Nếu estimator PX4 hoặc flight state không hợp lệ:

```text
PX4 failsafe có ưu tiên cao nhất
```

---

## 16. PX4 integration

Pipeline ưu tiên xuất:

```text
TrajectorySetpoint.position
TrajectorySetpoint.velocity
TrajectorySetpoint.acceleration
```

Không đưa trực tiếp disturbance compensation xuống mixer trong cấu hình chuẩn.

### Hover

- Giữ position setpoint.
- Acceleration compensation đóng vai trò feedforward.

### Moving

- Giữ velocity command tức thời.
- Cộng acceleration feedforward hoặc velocity correction.

### Offboard

- Duy trì heartbeat hợp lệ.
- Kiểm tra mode priority.
- Không publish position/velocity/acceleration mâu thuẫn.
- Có timeout và fallback.

---

## 17. Kiến trúc real-time

### Companion computer đa nhân

```text
Thread 1: acquisition/cache
Thread 2: AeroDynaSense
Thread 3: HGDO
Thread 4: UIO
Thread 5: AeroComp PX4 Runtime
Thread 6: logging
```

### Flight controller một lõi

Không coi multithreading là multicore.

Dùng:

- Work queue ưu tiên cao cho compensation output.
- Work queue riêng hoặc thấp hơn cho observer benchmark.
- Logging không blocking.
- Fixed-size memory.
- Không malloc/new trong control cycle.

---

## 18. Double buffering

State:

```text
Buffer A: producer ghi
Buffer B: consumer đọc
Atomic pointer swap
```

Observer output:

```text
latest_hgdo
latest_uio
```

Mỗi output phải có:

```text
timestamp
sequence_number
valid
quality
execution_time
```

---

## 19. Ngân sách tính toán

Tại 100 Hz:

\[
T_s=10\text{ ms}
\]

Mục tiêu riêng module:

| Chỉ tiêu | Yêu cầu |
|---|---:|
| Average execution | < 0.8 ms |
| 99th percentile | < 2 ms |
| Worst-case | < 3 ms |
| Output jitter | < 1–2 ms |
| Deadline miss | 0 |
| Setpoint age | < 20 ms |

Ngân sách toàn pipeline:

| Chỉ tiêu | Yêu cầu |
|---|---:|
| Average | < 3 ms |
| 99th percentile | < 6 ms |
| Worst-case | < 8 ms |
| CPU headroom | ≥ 40% |

---

## 20. Watchdog

Watchdog kiểm tra:

- Data age.
- Observer age.
- Thread heartbeat.
- Deadline misses.
- NaN/Inf.
- Excessive saturation.
- Excessive disagreement.
- PX4 Offboard status.
- Communication drop.

Nếu thread critical không cập nhật đúng hạn:

```text
disable compensation
retain PX4 nominal controller
```

---

## 21. Logging

### 100 Hz trong thử nghiệm

```text
mode
command
measured velocity
predicted velocity
residual
Mahalanobis
CUSUM
confidence
HGDO estimate
UIO estimate
selected estimate
raw compensation
limited compensation
PX4 output
execution times
validity flags
```

### 20–50 Hz khi vận hành

Chỉ giữ các biến chính và event.

Logging thread không được block control loop.

---

## 22. Tiêu chí nghiệm thu

### Hover

- RMS position error.
- Peak position excursion.
- Time-to-compensation.
- Settling time.
- Control effort.
- Saturation percentage.

### Moving

- Velocity RMSE.
- Error theo hướng command.
- Error vuông góc command.
- Rise time sau step command.
- Overshoot.
- Compensation latency.

### Safety

- Không direct mixer injection.
- Không NaN/Inf.
- Không stale estimate được sử dụng.
- Không deadline miss.
- Fallback về PX4 nominal thành công.
- Không chattering khi detector bật/tắt.

---

## 23. Kiến trúc phần mềm

```cpp
class AeroCompPX4Runtime {
public:
    Px4Command update(const DynaSenseOutput& detection,
                      const ObserverBundle& observers,
                      const Px4State& px4_state,
                      const InstantCommand& command);

private:
    ObserverSelector selector;
    CompensationLaw compensator;
    CompensationLimiter limiter;
    OutputFilter output_filter;
    FallbackManager fallback;
    RuntimeWatchdog watchdog;
};
```

---

## 24. Giao diện đầu ra

```cpp
struct CompensationOutput {
    uint64_t timestamp;
    ObserverType selected_observer;
    Vector2f selected_disturbance;
    Vector2f raw_accel_compensation;
    Vector2f final_accel_compensation;
    float effective_confidence;
    bool saturated;
    bool fallback_active;
    bool valid;
};

struct Px4Command {
    Vector3f position_setpoint;
    Vector3f velocity_setpoint;
    Vector3f acceleration_setpoint;
    float yaw_setpoint;
    uint64_t timestamp;
    bool valid;
};
```
