# AEGIS — Giai đoạn 1: Adaptive External-force Guidance and Integration

## 1. Mục tiêu

**AEGIS — Adaptive External-force Guidance and Integration System** nhận confidence từ SAGE và disturbance estimate từ WISE để tạo tín hiệu bù an toàn cho PX4.

AEGIS phải hỗ trợ:

- **Hover:** giữ position setpoint, chống trôi do gió.
- **Moving:** bám lệnh `vx_ref, vy_ref` tức thời, không giả định có đường đi từ điểm hiện tại đến đích.
- Acceleration feedforward là giao diện ưu tiên.
- Velocity correction chỉ là phương án dự phòng.
- Không điều khiển trực tiếp mixer trong cấu hình chuẩn.

## 2. Chính sách ghi đè

Chỉ dùng:

```text
config/current/
artifacts/current/
reports/current/
```

Không tạo `v1`, `v1.1`, `final`, `latest`.

Quy trình ghi đè:

1. Sinh kết quả vào `current.tmp/`.
2. Kiểm tra schema, unit test, replay và runtime.
3. Chỉ atomic replace `current/` khi tất cả kiểm tra PASS.
4. Nếu FAIL, giữ nguyên artifact đang hoạt động.
5. Lưu Git commit và hash của SAGE, WISE, PX4 parameters.

## 3. Cấu trúc source code

```text
aegis/
├── config/current/
│   ├── guidance.yaml
│   ├── adaptation.yaml
│   ├── integration.yaml
│   └── runtime.yaml
├── artifacts/current/
├── src/aegis/
│   ├── interfaces/
│   ├── adaptation/
│   ├── guidance/
│   ├── integration/
│   └── runtime/
├── tests/
└── scripts/
```

Các component chính:

```text
ConfidenceAdapter
GainScheduler
HoverGuidance
MovingGuidance
CommandFrame
AccelerationFeedforward
VelocityCorrection
Px4SetpointAdapter
AegisEngine
```

Mỗi class chỉ có một trách nhiệm.

---

# STEP 1 — Khóa giao diện dữ liệu

## Input bắt buộc

```text
timestamp
mode: HOVER hoặc MOVING
sage_confidence
sage_data_quality

vx_ref, vy_ref
optional ax_ref, ay_ref
px, py
vx, vy

selected_disturbance_x
selected_disturbance_y
observer_quality
observer_valid

estimator_valid
offboard_valid
actuator_saturated
tilt_saturated
thrust_saturated
```

## Output bắt buộc

```text
effective_confidence
raw_compensation_xy
limited_compensation_xy
output_type
PX4 setpoint
fallback_state
valid
timestamp
```

## Yêu cầu phải đạt

- [ ] Disturbance và compensation dùng cùng frame.
- [ ] Đơn vị disturbance là `m/s²`.
- [ ] Quy ước dấu được kiểm chứng.
- [ ] Input/output Python và C++ tương thích.
- [ ] Không field không rõ đơn vị.
- [ ] Timestamp cùng clock domain.

---

# STEP 2 — Khóa tần số và deadline

Tần số chính:

\[
f_s=100\text{ Hz},\qquad T_s=0.01\text{ s}
\]

| Khối | Tần số |
|---|---:|
| AEGIS internal loop | 100 Hz |
| Compensation update | 100 Hz |
| Safety checks | 100 Hz |
| PX4 uORB output | 100 Hz |
| ROS 2/MAVLink output | 50 Hz mặc định |
| Diagnostic | 10–20 Hz |
| Logging thử nghiệm | 100 Hz |
| Logging vận hành | 20–50 Hz |

## Yêu cầu phải đạt

- [ ] Average execution < 0.8 ms.
- [ ] P99 < 2 ms.
- [ ] Worst-case < 3 ms.
- [ ] Deadline miss = 0.
- [ ] Output jitter < 2 ms.
- [ ] CPU headroom toàn hệ thống ≥ 40%.

---

# STEP 3 — Xây dựng Effective Confidence

Confidence hiệu dụng:

\[
g_{eff}
=
g_{SAGE}
q_{data}
q_{observer}
q_{runtime}
\]

Giới hạn:

\[
0\le g_{eff}\le1
\]

Áp dụng rate limit:

\[
|g_{eff,k}-g_{eff,k-1}|
\le \dot g_{max}T_s
\]

## Yêu cầu

- Observer invalid → `g_eff = 0`.
- Data quality thấp → giảm compensation.
- Không bật từ 0 lên 1 trong một mẫu.
- Confidence giảm nhanh hơn hoặc bằng tốc độ tăng khi có lỗi.
- Không dùng confidence để vượt safety limits.

## Checklist

- [ ] Bound `[0,1]`.
- [ ] Rise/fall limiter.
- [ ] Invalid observer handling.
- [ ] Low-quality handling.
- [ ] No chattering.

---

# STEP 4 — Xây dựng Adaptive External-force Compensation

WISE xuất:

\[
\hat{\mathbf d}_{xy}
=
\begin{bmatrix}
\hat d_x\\
\hat d_y
\end{bmatrix}
\]

Bù thô:

\[
\mathbf a_{comp,raw}
=
-g_{eff}K_{d,m}\hat{\mathbf d}_{xy}
\]

với:

\[
m\in\{HOVER,MOVING\}
\]

Gain:

\[
K_{d,m}
=
K_{base,m}K_{adapt}
\]

Có thể giảm gain khi:

- Observer quality giảm.
- Actuator gần saturation.
- Tilt/thrust reserve thấp.
- Observer disagreement lớn.

Không tăng gain vô hạn theo độ lớn gió.

## Checklist

- [ ] Gain Hover riêng.
- [ ] Gain Moving riêng.
- [ ] Gain min/max.
- [ ] Quality-based reduction.
- [ ] Saturation-based reduction.
- [ ] Gain transition mềm.
- [ ] Không hard-code gain.

---

# STEP 5 — Xây dựng Hover Guidance

Mục tiêu:

- Không thay đổi position setpoint.
- Tạo acceleration feedforward chống disturbance.
- Không tích lũy correction vô hạn.

Luật ưu tiên:

\[
\mathbf a_{sp}
=
\mathbf a_{PX4,pos}
+
\mathbf a_{comp}
\]

Nếu chỉ có velocity interface:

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
\mathbf v_{PX4,pos}
+
\mathbf v_{comp}
\]

với:

\[
0<\lambda_H<1
\]

Bắt buộc:

- Leaky integration.
- Anti-windup.
- Velocity correction limit.
- Reset mềm khi disarm/land.
- Không reset cứng chỉ vì chuyển mode.

## Checklist

- [ ] Position setpoint bất biến.
- [ ] Acceleration feedforward hoàn tất.
- [ ] Velocity fallback hoàn tất.
- [ ] Anti-windup hoàn tất.
- [ ] Wind-clear decay hoàn tất.
- [ ] Hover limit riêng.

---

# STEP 6 — Xây dựng Moving Guidance

Moving bám lệnh tức thời:

\[
\mathbf v_{ref,k}
=
\begin{bmatrix}
v_{x,ref,k}\\
v_{y,ref,k}
\end{bmatrix}
\]

Không dùng waypoint hoặc future trajectory.

Luật ưu tiên:

\[
\mathbf a_{sp,k}
=
\mathbf a_{nominal,k}
+
\mathbf a_{comp,k}
\]

Nếu chỉ có velocity:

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

## Yêu cầu

- Không overwrite command.
- Correction chỉ được cộng vào command.
- Có command-change moderation.
- Có compensation limit.
- Không dùng path planning.

## Checklist

- [ ] Command semantics giữ nguyên.
- [ ] Acceleration correction hoàn tất.
- [ ] Velocity fallback hoàn tất.
- [ ] Step-command handling.
- [ ] Direction reversal handling.
- [ ] Moving limit riêng.

---

# STEP 7 — Command-aligned Guidance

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

Chiếu disturbance:

\[
d_\parallel=\mathbf e_\parallel^T\hat{\mathbf d}
\]

\[
d_\perp=\mathbf e_\perp^T\hat{\mathbf d}
\]

Bù:

\[
\mathbf a_{comp}
=
-g_{eff}
\left(
K_\parallel d_\parallel\mathbf e_\parallel
+
K_\perp d_\perp\mathbf e_\perp
\right)
\]

Có thể dùng:

\[
K_\perp>K_\parallel
\]

nếu ưu tiên không bị gió đẩy lệch hướng command.

## Checklist

- [ ] Near-zero command fallback.
- [ ] 8-direction unit tests.
- [ ] Frame chuyển mượt.
- [ ] Gain song song/vuông góc khóa.
- [ ] Không singularity tại vận tốc gần 0.

---

# STEP 8 — PX4 Integration

Giao diện ưu tiên:

```text
TrajectorySetpoint.position
TrajectorySetpoint.velocity
TrajectorySetpoint.acceleration
```

## Hover

- Giữ position setpoint.
- Dùng acceleration feedforward.

## Moving

- Giữ velocity command.
- Cộng acceleration feedforward.
- Nếu velocity-only, cộng correction giới hạn.

## Yêu cầu

- Không publish field mâu thuẫn.
- Offboard heartbeat hợp lệ.
- Có timeout.
- Mất Offboard → bỏ compensation.
- PX4 nominal controller luôn khả dụng.
- Không direct mixer injection.

## Checklist

- [ ] PX4 message mapping.
- [ ] Hover integration.
- [ ] Moving integration.
- [ ] Offboard timeout.
- [ ] Timestamp.
- [ ] Nominal fallback.

---

# STEP 9 — Xây dựng AegisEngine

```python
class AegisEngine:
    def update(self, sample: AegisInput) -> AegisOutput:
        health = self.health.evaluate(sample)

        if not health.allow_compensation:
            return self.fallback.safe_output(sample)

        g_eff = self.confidence.compute(sample, health)
        gain = self.scheduler.compute(sample, g_eff)
        raw = self.compensator.compute(sample, g_eff, gain)
        guided = self.guidance.apply(sample, raw)
        output = self.px4_adapter.build(sample, guided)

        return self.output_builder.build(...)
```

## Clean code

- Immutable input/output.
- Không global mutable state.
- Không dynamic allocation trong vòng C++.
- Không logging blocking.
- Không file I/O trong `update()`.
- Không PX4 logic trong compensation core.
- Không observer-specific logic trong guidance.
- Safe output nếu lỗi nội bộ.

## Checklist

- [ ] Interface hoàn tất.
- [ ] Dependency injection.
- [ ] Safe output.
- [ ] Unit tests.
- [ ] Integration tests.
- [ ] Static analysis.
- [ ] Python/C++ parity.

---

# STEP 10 — Export artifact

```text
artifacts/current/
├── gains/
│   ├── hover.yaml
│   └── moving.yaml
├── integration/
│   └── px4_mapping.yaml
├── adaptation/
│   └── confidence_policy.yaml
└── metadata/
    ├── sage_hash.txt
    ├── wise_hash.txt
    ├── px4_parameter_hash.txt
    ├── aegis_hash.txt
    └── checksum.txt
```

## Checklist

- [ ] Schema hợp lệ.
- [ ] Dependency hashes đúng.
- [ ] Loader Python/C++ đạt.
- [ ] Corruption detection.
- [ ] Atomic overwrite.

---

# Definition of Done

Giai đoạn 1 hoàn tất khi AEGIS tạo được correction thích nghi theo confidence và mode, giữ đúng ý nghĩa lệnh Hover/Moving, tích hợp qua PX4 setpoint, chạy 100 Hz trong deadline, và chỉ ghi đè `artifacts/current/` khi toàn bộ kiểm tra PASS.
